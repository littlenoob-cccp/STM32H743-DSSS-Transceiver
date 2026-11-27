#include "rx_dsp.h"
#include "rx_tracking.h"
#include "pn1000.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <assert.h>

static uint16_t frame[RX_FRAME_SAMPLES];
static uint32_t rng=0xa14531deU;
static float noise(void) {
    rng=1664525U*rng+1013904223U;
    return (float)(rng>>8)*(2.0f/16777216.0f)-1.0f;
}
static void synth(double delay, double f, double phase, float amplitude, float noise_amp)
{
    for(unsigned n=0;n<RX_FRAME_SAMPLES;n++) {
        unsigned chip=(unsigned)(RX_Wrap(n-delay,RX_FRAME_SAMPLES)/RX_SAMPLES_PER_CHIP);
        double sign = F_PN1000[chip] ? -1.0 : 1.0;
        double y=2048.0+sign*amplitude*cos(RX_TWO_PI*f*n/RX_SAMPLE_RATE+phase)+noise_amp*noise();
        if(y<0)y=0;
        if(y>4095)y=4095;
        frame[n]=(uint16_t)lround(y);
    }
}
static void check_case(double delay, double f, double phase, float noise_amp)
{
    RxObservation a,b;
    synth(delay,f,phase,540.0f,noise_amp);
    bool ok=RX_Acquire(frame,&a);
    printf("acq %d delay %.3f vs %.3f f %.2f vs %.2f coh %.3f ratio %.2f phase %.3f\n",ok,a.delay_samples,delay,a.frequency_hz,f,a.coherence,a.peak_ratio,a.phase_rad);
    assert(ok);
    assert(fabs(RX_WrapSigned(a.delay_samples-delay,RX_FRAME_SAMPLES))<1.5);
    assert(fabs(a.frequency_hz-f)<100.0);
    double center_phase=RX_WrapSigned(phase+RX_TWO_PI*f*(RX_FRAME_SAMPLES-1U)/(2.0*RX_SAMPLE_RATE),RX_TWO_PI);
    assert(fabs(RX_WrapSigned(a.phase_rad-center_phase,RX_TWO_PI))<0.35);
    assert(RX_Track(frame,(float)RX_Wrap(delay+3.0,RX_FRAME_SAMPLES),(float)f,7,&b));
    assert(fabs(RX_WrapSigned(b.delay_samples-delay,RX_FRAME_SAMPLES))<1.5);
}

static void stream_test(double ppm, double fm_start)
{
    RxTracking t;RX_TrackingReset(&t);
    const double period=RX_FRAME_SAMPLES*(1.0+ppm*1e-6);
    const double initial_delay=15799.4;
    const uint32_t origin=0xfff90000U;
    uint64_t elapsed=0;
    unsigned accepted=0;
    for(unsigned b=0;b<100U;++b) {
        for(unsigned n=0;n<RX_FRAME_SAMPLES;++n) {
            double sample=(double)elapsed+n;
            unsigned k=(unsigned)(RX_Wrap(sample-initial_delay,period)*RX_CODE_CHIPS/period);
            double s=sample/RX_SAMPLE_RATE;
            double cycles=4000000.0*s+5000.0*(cos(0.2*fm_start)-cos(0.2*(fm_start+s)))/0.2;
            double y=2048+(F_PN1000[k]?-1:1)*500*cos(RX_TWO_PI*cycles+0.77)+70*noise();
            frame[n]=(uint16_t)lround(y);
        }
        uint32_t tick=origin+(uint32_t)(elapsed*RX_SAMPLE_TICKS);
        RxObservation obs;
        bool ok=t.valid?RX_Track(frame,RX_TrackingDelayAt(&t,tick),(float)t.carrier_hz,12,&obs):RX_Acquire(frame,&obs);
        if(ok){RX_TrackingAccept(&t,tick,&obs);++accepted;}
        else RX_TrackingReject(&t);
        elapsed+=RX_FRAME_SAMPLES*(b%4U==0U?3U:1U);
    }
    printf("FM stream ppm=%+.0f start=%.2fs accepted=%u/100 code %.3f (true %.3f) ticks locked=%d\n",ppm,fm_start,accepted,t.code.period_ticks,period*RX_SAMPLE_TICKS,t.locked);
    assert(accepted>95U && t.locked);
    assert(fabs(t.code.period_ticks-period*RX_SAMPLE_TICKS)<8.0);
}
int main(void)
{
    RX_DspInit();
    check_case(0,4000000,0.1,0);
    check_case(1234,4005000,2.4,45);
    check_case(19991,3995000,-2.1,80);
    check_case(8888.3,4006100,1.0,120);
    check_case(16666.0,3993900,-0.7,160);
    stream_test(100,7.85);
    stream_test(-100,23.56);
    RxObservation a;
    for(unsigned i=0;i<RX_FRAME_SAMPLES;i++) frame[i]=(uint16_t)(2048+80*noise());
    assert(!RX_Acquire(frame,&a));
    /* Unspread carrier must not pass the known-code correlator. */
    for(unsigned i=0;i<RX_FRAME_SAMPLES;i++) frame[i]=(uint16_t)(2048+500*cos(RX_TWO_PI*4000000*i/RX_SAMPLE_RATE));
    assert(!RX_Acquire(frame,&a));
    puts("PASS: full-period acquisition, +/-6.1 kHz, code wrap, tracking, noise/unspread rejection");
    return 0;
}
