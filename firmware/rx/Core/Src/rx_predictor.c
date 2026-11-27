#include "rx_predictor.h"
#include "rx_dsp.h"
#include <math.h>
#include <string.h>

static double bound(double x,double lo,double hi)
{
    return fmin(hi,fmax(lo,x));
}

void RX_PredictorReset(RxCarrierPredictor *k)
{
    memset(k,0,sizeof *k);
}

static void seed(RxCarrierPredictor *k,uint32_t tick,double phase_rad,
                 double frequency_hz,double slew_hz_s)
{
    RX_PredictorReset(k);
    k->tick=tick;
    k->x[0]=RX_WrapSigned(phase_rad/RX_TWO_PI,1.0);
    k->x[1]=frequency_hz-RX_CARRIER_HZ;
    k->x[2]=bound(slew_hz_s,-1800.0,1800.0);
    k->p[0][0]=0.0004;
    k->p[1][1]=16.0;
    k->p[2][2]=40000.0;
    k->valid=true;
    k->observations=1U;
}

/* Independent implementation of a constant-frequency-rate state model.
   The white jerk process permits changing slope without prescribing any
   particular transmitter modulation law. Frequencies remain in Hz. */
static void predict(RxCarrierPredictor *k,double dt)
{
    const double d2=dt*dt,d3=d2*dt,d4=d3*dt,d5=d4*dt;
    const double f[3][3]={{1.0,dt,0.5*d2},{0.0,1.0,dt},{0.0,0.0,1.0}};
    const double q[3][3]={{d5/20.0,d4/8.0,d3/6.0},
                           {d4/8.0,d3/3.0,d2/2.0},
                           {d3/6.0,d2/2.0,dt}};
    double a[3][3]={{0}},p[3][3]={{0}};
    for(unsigned i=0;i<3U;++i)
        for(unsigned j=0;j<3U;++j)
            for(unsigned m=0;m<3U;++m) a[i][j]+=f[i][m]*k->p[m][j];
    for(unsigned i=0;i<3U;++i)
        for(unsigned j=0;j<3U;++j) {
            for(unsigned m=0;m<3U;++m) p[i][j]+=a[i][m]*f[j][m];
            p[i][j]+=RX_PREDICTOR_JERK_PSD*q[i][j];
        }
    memcpy(k->p,p,sizeof p);
    k->x[0]=RX_WrapSigned(k->x[0]+(RX_CARRIER_HZ+k->x[1])*dt+
                          0.5*k->x[2]*d2,1.0);
    k->x[1]+=k->x[2]*dt;
}

/* Sequential scalar measurements avoid a matrix inversion. Keep the
   covariance symmetric, and limit isolated measurement innovations. */
static void correct(RxCarrierPredictor *k,unsigned m,double error,double variance)
{
    const double s=k->p[m][m]+variance;
    double row[3],gain[3];
    for(unsigned i=0;i<3U;++i) {
        row[i]=k->p[m][i];
        gain[i]=k->p[i][m]/s;
    }
    for(unsigned i=0;i<3U;++i) {
        k->x[i]+=gain[i]*error;
        for(unsigned j=0;j<3U;++j) k->p[i][j]-=gain[i]*row[j];
    }
    for(unsigned i=0;i<3U;++i) {
        k->p[i][i]=fmax(k->p[i][i],1e-15);
        for(unsigned j=i+1U;j<3U;++j) {
            double p=0.5*(k->p[i][j]+k->p[j][i]);
            k->p[i][j]=k->p[j][i]=p;
        }
    }
}

bool RX_PredictorObserve(RxCarrierPredictor *k,uint32_t tick,double phase_rad,
                         double frequency_hz,double initial_slew_hz_s)
{
    if(!isfinite(phase_rad)||!isfinite(frequency_hz)||
       !isfinite(initial_slew_hz_s)||fabs(frequency_hz-RX_CARRIER_HZ)>RX_FREQ_SEARCH_HZ)
        return false;
    const double dt=(double)(int32_t)(tick-k->tick)/RX_TIMER_HZ;
    if(k->valid && dt==0.0) return true;
    if(!k->valid || dt<=0.0 || dt>0.050) {
        seed(k,tick,phase_rad,frequency_hz,initial_slew_hz_s);
        return true;
    }
    predict(k,dt);
    double pe=RX_WrapSigned(phase_rad/RX_TWO_PI-k->x[0],1.0);
    correct(k,0U,bound(pe,-0.12,0.12),RX_PREDICTOR_PHASE_VAR);
    double fe=frequency_hz-RX_CARRIER_HZ-k->x[1];
    correct(k,1U,bound(fe,-8.0,8.0),RX_PREDICTOR_FREQ_VAR);
    k->x[0]=RX_WrapSigned(k->x[0],1.0);
    k->x[1]=bound(k->x[1],-RX_FREQ_SEARCH_HZ,RX_FREQ_SEARCH_HZ);
    k->x[2]=bound(k->x[2],-1800.0,1800.0);
    k->tick=tick;
    if(k->observations<1000U)++k->observations;
    return true;
}

bool RX_PredictorAt(const RxCarrierPredictor *k,uint32_t tick,
                    double *phase_rad,double *frequency_hz,double *slew_hz_s)
{
    if(!k->valid)return false;
    const double dt=(double)(int32_t)(tick-k->tick)/RX_TIMER_HZ;
    if(fabs(dt)>0.060)return false;
    *frequency_hz=RX_CARRIER_HZ+k->x[1]+k->x[2]*dt;
    *phase_rad=RX_TWO_PI*RX_WrapSigned(k->x[0]+
                      (RX_CARRIER_HZ+k->x[1]+0.5*k->x[2]*dt)*dt,1.0);
    *slew_hz_s=k->x[2];
    return true;
}
