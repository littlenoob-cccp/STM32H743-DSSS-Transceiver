#include "rx_dsp.h"
#include "pn1000.h"
#include <math.h>
#include <string.h>

/* Portable floating-point DSP. Keep large work arrays in AXI SRAM on H743. */
#ifdef STM32H743xx
#define WORK __attribute__((section(".rx_work"), aligned(32)))
#else
#define WORK
#endif
#define N RX_FRAME_SAMPLES
#define HALF_CHIP (RX_SAMPLES_PER_CHIP / 2U)
#define COARSE_N (RX_CODE_CHIPS * 2U)
#define FFT_N 4096U
#define SQUARE_BLOCK 400U /* 20 us; unambiguous residual +/-12.5 kHz */
_Static_assert(RX_FRAME_SAMPLES == 20000 && HALF_CHIP == 10, "DSP assumes 20 MSPS");
_Static_assert(2U * COARSE_N - 1U <= FFT_N, "linear correlation size");
_Static_assert(N % SQUARE_BLOCK == 0, "whole FLL blocks");

typedef struct { float re, im; } Cx;
static Cx prefix[N+1] WORK;
static Cx spectrum[FFT_N] WORK;
static Cx reference[FFT_N] WORK;
static Cx twiddle[FFT_N/2] WORK;
static bool initialized;

static Cx add(Cx a, Cx b) { return (Cx){a.re+b.re,a.im+b.im}; }
static Cx sub(Cx a, Cx b) { return (Cx){a.re-b.re,a.im-b.im}; }
static Cx mul(Cx a, Cx b) { return (Cx){a.re*b.re-a.im*b.im,a.re*b.im+a.im*b.re}; }
static Cx cx_conj(Cx a) { return (Cx){a.re,-a.im}; }
static float power(Cx a) { return a.re*a.re+a.im*a.im; }

double RX_Wrap(double x, double p) { x=fmod(x,p); return x < 0.0 ? x+p : x; }
double RX_WrapSigned(double x, double p) { return RX_Wrap(x+p*0.5,p)-p*0.5; }

static void fft(Cx *a, bool inverse)
{
    for (unsigned i=1,j=0; i<FFT_N; ++i) {
        unsigned bit=FFT_N>>1;
        for (; j&bit; bit>>=1) j ^= bit;
        j ^= bit;
        if (i<j) { Cx t=a[i]; a[i]=a[j]; a[j]=t; }
    }
    for (unsigned len=2; len<=FFT_N; len<<=1) {
        unsigned half=len>>1, stride=FFT_N/len;
        for (unsigned i=0; i<FFT_N; i+=len)
            for (unsigned j=0; j<half; ++j) {
                Cx w=twiddle[j*stride];
                if (inverse) w.im=-w.im;
                Cx u=a[i+j], v=mul(w,a[i+j+half]);
                a[i+j]=add(u,v); a[i+j+half]=sub(u,v);
            }
    }
    if (inverse) for (unsigned i=0; i<FFT_N; ++i) {
        a[i].re *= 1.0f/FFT_N; a[i].im *= 1.0f/FFT_N;
    }
}

void RX_DspInit(void)
{
    for (unsigned i=0; i<FFT_N/2; ++i) {
        float a=(float)(-RX_TWO_PI*i/FFT_N);
        twiddle[i]=(Cx){cosf(a),sinf(a)};
    }
    memset(reference,0,sizeof reference);
    for (unsigned i=0; i<COARSE_N; ++i)
        reference[i].re=F_PN1000[i/2U] ? -1.0f : 1.0f;
    fft(reference,false);
    for (unsigned i=0; i<FFT_N; ++i) reference[i]=cx_conj(reference[i]);
    initialized=true;
}

static inline float adc_code(uint16_t raw)
{
    raw &= 0x0fffU;
#if RX_ADC_OFFSET_BINARY
    return (float)raw;
#else
    return (float)((int32_t)(raw ^ 0x800U)-2048);
#endif
}

/* The squared carrier has a tone near 8 MHz independent of the BPSK sign.
 * It supplies the initial frequency estimate; it does NOT generate B'. */
static bool measure_carrier(const uint16_t *x, RxObservation *out, float *mean)
{
    float sum=0.0f;
    uint16_t lo=4095U, hi=0U;
    for (unsigned n=0; n<N; ++n) {
        uint16_t code=x[n]&4095U;
        float v=adc_code(code);
        sum+=v;
        if (code<lo) lo=code;
        if (code>hi) hi=code;
    }
    *mean=sum/N;
    /* Re-sum centered power below to avoid cancellation at small amplitudes. */
    out->minimum=lo; out->maximum=hi;
    static const float c[5]={1.0f,-0.809016994f,0.309016994f,0.309016994f,-0.809016994f};
    static const float s[5]={0.0f,-0.587785252f,0.951056516f,-0.951056516f,0.587785252f};
    Cx cross={0,0}, prev={0,0};
    float qsum=0.0f, tone=0.0f;
    for (unsigned n=0; n<N; n+=SQUARE_BLOCK) {
        Cx v={0,0};
        for (unsigned k=0; k<SQUARE_BLOCK; k+=5) {
            /* Multiplication by the exact periodic 8 MHz oscillator. */
            for (unsigned j=0; j<5; ++j) {
                float t=adc_code(x[n+k+j])-*mean; t*=t;
                qsum+=t; v.re+=t*c[j]; v.im+=t*s[j];
            }
        }
        tone+=sqrtf(power(v));
        if (n) cross=add(cross,mul(v,cx_conj(prev)));
        prev=v;
    }
    out->rms_codes=sqrtf(qsum/N);
    if (out->rms_codes<RX_MIN_RMS_CODES || qsum<=0.0f || tone<0.06f*qsum || power(cross)<=0.0f)
        return false;
    float residual=atan2f(cross.im,cross.re)*(float)(RX_SAMPLE_RATE/(2.0*RX_TWO_PI*SQUARE_BLOCK));
    out->frequency_hz=(float)RX_CARRIER_HZ+residual;
    return fabsf(residual)<(float)RX_FREQ_SEARCH_HZ;
}

/* Complex downconversion, then prefix sums allow exact rectangular-chip
 * correlations in O(1000) per delay hypothesis instead of O(20000). */
static void mix_prefix(const uint16_t *x, float mean, float freq)
{
    const float w=(float)(-RX_TWO_PI*freq/RX_SAMPLE_RATE);
    Cx step={cosf(w),sinf(w)}, osc={1,0}, acc={0,0};
    prefix[0]=acc;
    for (unsigned n=0; n<N; ++n) {
        float v=adc_code(x[n])-mean;
        acc.re+=v*osc.re; acc.im+=v*osc.im;
        prefix[n+1]=acc;
        osc=mul(osc,step);
        if ((n&255U)==255U) {
            /* Limit recurrence gain error and phase error on a 1 ms block. */
            double a=-RX_TWO_PI*(double)freq*(double)(n+1U)/RX_SAMPLE_RATE;
            osc=(Cx){(float)cos(a),(float)sin(a)};
        }
    }
}

static unsigned wrap_shift(int d)
{
    d%=(int)N; if(d<0)d+=(int)N; return (unsigned)d;
}

static Cx correlation(int shift)
{
    unsigned a=wrap_shift(shift);
    Cx result={0,0};
    for (unsigned k=0; k<RX_CODE_CHIPS; ++k) {
        unsigned b=a+RX_SAMPLES_PER_CHIP;
        Cx v;
        if (b<=N) v=sub(prefix[b],prefix[a]);
        else v=add(sub(prefix[N],prefix[a]),prefix[b-N]);
        result=F_PN1000[k] ? sub(result,v) : add(result,v);
        a=b>=N ? b-N : b;
    }
    return result;
}

static bool refine(int center, unsigned radius, RxObservation *out)
{
    int best=center;
    float bestp=-1.0f;
    Cx prompt={0,0};
    for (int d=-(int)radius; d<=(int)radius; ++d) {
        Cx v=correlation(center+d);
        float p=power(v);
        if (p>bestp) { bestp=p; best=center+d; prompt=v; }
    }
    float left=power(correlation(best-1)), right=power(correlation(best+1));
    float denom=left-2.0f*bestp+right;
    float subchip=denom < -1e-10f ? 0.5f*(left-right)/denom : 0.0f;
    subchip=fmaxf(-0.5f,fminf(0.5f,subchip));
    out->delay_samples=(float)RX_Wrap((double)wrap_shift(best)+subchip,(double)N);
    /* The integrated prompt phase is naturally measured at the midpoint of
       the block, rather than at its first sample. This avoids a large phase
       bias when the coarse frequency estimator has a small residual error. */
    double mid_phase=RX_TWO_PI*(double)out->frequency_hz*((double)N-1.0)/(2.0*RX_SAMPLE_RATE);
    out->phase_rad=(float)RX_WrapSigned(atan2f(prompt.im,prompt.re)+mid_phase,RX_TWO_PI);
    out->coherence=1.414213562f*sqrtf(fmaxf(bestp,0.0f))/(N*out->rms_codes);
    return isfinite(out->coherence) && out->coherence>=RX_MIN_COHERENCE;
}

bool RX_Acquire(const uint16_t x[RX_FRAME_SAMPLES], RxObservation *out)
{
    if (!initialized) RX_DspInit();
    memset(out,0,sizeof *out);
    float mean;
    if (!measure_carrier(x,out,&mean)) return false;
    mix_prefix(x,mean,out->frequency_hz);
    memset(spectrum,0,sizeof spectrum);
    for (unsigned i=0; i<COARSE_N; ++i)
        spectrum[i]=sub(prefix[(i+1U)*HALF_CHIP],prefix[i*HALF_CHIP]);
    fft(spectrum,false);
    for (unsigned i=0; i<FFT_N; ++i) spectrum[i]=mul(spectrum[i],reference[i]);
    fft(spectrum,true);
    /* Zero-padded linear correlation folded at the actual 2000-sample period. */
    unsigned best=0;
    float bestp=0.0f, second=0.0f;
    for (unsigned i=0; i<COARSE_N; ++i) {
        Cx v=spectrum[i];
        if(i) v=add(v,spectrum[FFT_N-COARSE_N+i]);
        float p=power(v);
        if(p>bestp) {bestp=p;best=i;}
    }
    for (unsigned i=0; i<COARSE_N; ++i) {
        unsigned dist=(i+COARSE_N-best)%COARSE_N;
        if(dist<=4U||dist>=COARSE_N-4U) continue;
        Cx v=spectrum[i]; if(i)v=add(v,spectrum[FFT_N-COARSE_N+i]);
        float p=power(v); if(p>second)second=p;
    }
    out->peak_ratio=sqrtf(bestp/fmaxf(second,1e-10f));
    if(out->peak_ratio<RX_MIN_ACQUIRE_RATIO) return false;
    return refine((int)(best*HALF_CHIP),HALF_CHIP+1U,out);
}

bool RX_Track(const uint16_t x[RX_FRAME_SAMPLES], float delay, float frequency, unsigned radius, RxObservation *out)
{
    memset(out,0,sizeof *out);
    float mean;
    if (!measure_carrier(x,out,&mean)) return false;
    /* For a 1 ms coherent integration, use the measured residual frequency.
     * Reject gross jumps inconsistent with the previous locked oscillator. */
    if (fabsf(out->frequency_hz-frequency)>1800.0f) return false;
    mix_prefix(x,mean,out->frequency_hz);
    if(radius<2U)radius=2U;
    if(radius>32U)radius=32U;
    int center=(int)lroundf(delay);
    if(radius>6U) {
        bool found=refine(center,6U,out);
        double shift=RX_WrapSigned((double)out->delay_samples-center,N);
        if(found&&fabs(shift)<5.0)return true;
    }
    return refine(center,radius,out);
}
