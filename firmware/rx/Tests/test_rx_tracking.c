#include "rx_tracking.h"
#include "pn1000.h"
#include <assert.h>
#include <stdio.h>
#include <math.h>

static void code_trace(double ppm)
{
    RxTracking t;RX_TrackingReset(&t);
    uint32_t start=0xffff0000U;
    double actual_period=RX_FRAME_TICKS*(1.0+ppm/1e6);
    double initial_delay=15343.0;
    uint64_t elapsed=0;
    for(unsigned n=0;n<400U;++n) {
        uint32_t tick=start+(uint32_t)elapsed;
        double delay=RX_Wrap(initial_delay-(double)elapsed,actual_period);
        RxObservation o={0};
        /* Small jitter in measured code boundary. */
        o.delay_samples=(float)((delay+1.2*sin(n*0.8))/RX_SAMPLE_TICKS);
        o.frequency_hz=4000000.0f;o.phase_rad=0.7f;o.coherence=0.98f;
        RX_TrackingAccept(&t,tick,&o);
        elapsed+=RX_FRAME_TICKS*(n%5==0?3U:1U);
    }
    assert(t.locked);
    printf("code %+.0f ppm: true %.3f ticks, tracked %.3f, error %.3f ticks\n",ppm,actual_period,t.code.period_ticks,t.code_error_ticks);
    assert(fabs(t.code.period_ticks-actual_period)<2.0);
    uint32_t after=start+(uint32_t)elapsed;
    uint16_t chip;
    uint32_t edge=RX_CodeFirstEdge(&t.code,after,&chip);
    assert((int32_t)(edge-after)>0);
    double max_error=0.0;
    for(unsigned n=0;n<500U;++n) {
        assert(F_PN1000[chip]!=F_PN1000[(chip+RX_CODE_CHIPS-1)%RX_CODE_CHIPS]);
        double edge_rel=(double)(uint32_t)(edge-start);
        double expected=initial_delay+chip*actual_period/RX_CODE_CHIPS+RX_CODE_CAL_TICKS;
        double err=fabs(RX_WrapSigned(edge_rel-expected,actual_period));
        if(err>max_error)max_error=err;
        uint16_t next=RX_CodeFollowingTransition(chip);
        uint32_t nextedge=RX_CodeNextEdge(&t.code,edge,chip,next);
        assert((int32_t)(nextedge-edge)>=150);
        edge=nextedge;chip=next;
    }
    printf("ROM edge scheduling max ideal-model error %.2f ns\n",max_error*1e9/RX_TIMER_HZ);
    assert(max_error<20.0); /* host model only, not end-to-end hardware tolerance */
    RX_TrackingReject(&t);RX_TrackingReject(&t);RX_TrackingReject(&t);
    assert(!t.valid&&!t.locked);
}

static double input_cycles(double time,double fm_start,int direction,double phase0)
{
    double sweep_time=fmax(0.0,time-fm_start);
    return 3999868.0*time+direction*5000.0*(cos(phase0)-cos(phase0+0.2*sweep_time))/0.2+0.34;
}

static void feedback_quantization(void)
{
    static uint32_t timestamps[RX_FEEDBACK_EDGES];
    const uint32_t origin=0xfffffe00U;
    const double spacing=RX_FEEDBACK_DIV/RX_CARRIER_HZ;
    const double first=0.125e-6;
    bool varying=false;
    for(unsigned i=0;i<RX_FEEDBACK_EDGES;++i) {
        double edge=first+i*spacing;
        double quantized=ceil(edge*RX_DDS_MCLK_HZ)/RX_DDS_MCLK_HZ;
        timestamps[i]=origin+(uint32_t)llround(quantized*RX_TIMER_HZ);
        if(i>1&&timestamps[i]-timestamps[i-1]!=timestamps[1]-timestamps[0])varying=true;
    }
    /* At a nominal 4 MHz the /2 capture observes alternating 37/38-MCLK
       intervals rather than revisiting a single clock position. */
    assert(varying);
    RxFeedbackObservation obs;
    uint32_t ftw=RX_DdsTuningWord(RX_CARRIER_HZ,RX_DDS_MCLK_HZ);
    assert(RX_FeedbackAnalyze(timestamps,RX_FEEDBACK_EDGES,ftw,&obs));
    assert(obs.sample_count==RX_FEEDBACK_EDGES);
    assert(fabs(obs.frequency_hz-RX_CARRIER_HZ)<0.25);
    double measured=(uint32_t)(obs.midpoint_tick-origin)+obs.midpoint_fraction;
    double ideal=(first+(RX_FEEDBACK_EDGES-1U)*spacing/2.0)*RX_TIMER_HZ;
    assert(fabs(measured-ideal)<RX_TIMER_HZ/RX_DDS_MCLK_HZ+0.5);
    assert(RX_FeedbackAnalyze(timestamps,RX_FEEDBACK_SWEEP_EDGES,ftw,&obs));
    assert(obs.sample_count==RX_FEEDBACK_SWEEP_EDGES);
    assert(fabs(obs.frequency_hz-RX_CARRIER_HZ)<0.5);
    measured=(uint32_t)(obs.midpoint_tick-origin)+obs.midpoint_fraction;
    ideal=(first+(RX_FEEDBACK_SWEEP_EDGES-1U)*spacing/2.0)*RX_TIMER_HZ;
    assert(fabs(measured-ideal)<RX_TIMER_HZ/RX_DDS_MCLK_HZ+0.5);
    assert(RX_FeedbackAnalyze(timestamps,RX_FEEDBACK_FAST_EDGES,ftw,&obs));
    assert(obs.sample_count==RX_FEEDBACK_FAST_EDGES);
    assert(fabs(obs.frequency_hz-RX_CARRIER_HZ)<0.5);
    measured=(uint32_t)(obs.midpoint_tick-origin)+obs.midpoint_fraction;
    ideal=(first+(RX_FEEDBACK_FAST_EDGES-1U)*spacing/2.0)*RX_TIMER_HZ;
    assert(fabs(measured-ideal)<RX_TIMER_HZ/RX_DDS_MCLK_HZ+0.5);
    assert(!RX_FeedbackAnalyze(timestamps,0U,ftw,&obs));
    puts("Feedback fit: /2 DDS clock positions, sub-tick midpoint and timer wrap passed");
}

static void feedback_staging(void)
{
    RxDdsLoop d;RX_DdsLoopReset(&d);
    RxTracking t;RX_TrackingReset(&t);
    t.carrier_slew_hz_s=1000.0;
    assert(RX_DdsLoopFeedbackCount(&d,&t)==RX_FEEDBACK_EDGES);
    d.locked=t.locked=true;
    d.narrow_tracking=true;
    assert(RX_DdsLoopFeedbackCount(&d,&t)==RX_FEEDBACK_EDGES);
    d.narrow_tracking=false;
    d.wide_stable_batches=5U;
    assert(RX_DdsLoopFeedbackCount(&d,&t)==
           (RX_DDS_WIDE_FAST_FEEDBACK?RX_FEEDBACK_SWEEP_EDGES:RX_FEEDBACK_EDGES));
    d.wide_stable_batches=6U;
    assert(RX_DdsLoopFeedbackCount(&d,&t)==
           (RX_DDS_WIDE_FAST_FEEDBACK?RX_FEEDBACK_FAST_EDGES:RX_FEEDBACK_EDGES));
    d.locked=false;
    assert(RX_DdsLoopFeedbackCount(&d,&t)==RX_FEEDBACK_EDGES);
    puts("DDS staged feedback: full acquisition, unchanged narrow, staged wide, full on lock loss");
}

static void dds_narrow_hysteresis(void)
{
    RxDdsLoop d;RX_DdsLoopReset(&d);
    RxTracking t;RX_TrackingReset(&t);
    RxFeedbackObservation obs={0};
    obs.frequency_hz=RX_CARRIER_HZ;
    obs.tuning_word=RX_DdsTuningWord(RX_CARRIER_HZ,RX_DDS_MCLK_HZ);
    d.locked=true;d.have_mid=true;d.filtered_target_hz=RX_CARRIER_HZ;
    t.locked=true;t.valid=true;
    const double frequency_offsets[]={0.0,6.0,6.0,0.0};
    const double slew[]={0.0,100.0,250.0,0.0};
    const bool expected_narrow[]={true,true,false,false};
    for(unsigned i=0;i<4U;++i) {
        obs.midpoint_tick+=RX_TIMER_HZ/100U;
        t.carrier_tick=obs.midpoint_tick;
        t.carrier_hz=RX_CARRIER_HZ+frequency_offsets[i];
        t.carrier_slew_hz_s=slew[i];
        assert(RX_DdsLoopUpdate(&d,&t,&obs,obs.midpoint_tick+RX_TIMER_HZ/2000U));
        assert(d.locked&&d.narrow_tracking==expected_narrow[i]);
    }
    puts("DDS hysteresis: enters on stable input, holds mild disturbance, exits on slew");
}

static void dds_narrow_rejects_isolated_noise(void)
{
    RxDdsLoop d;RX_DdsLoopReset(&d);
    RxTracking t;RX_TrackingReset(&t);
    RxFeedbackObservation obs={0};
    d.locked=true;d.have_mid=true;d.filtered_target_hz=RX_CARRIER_HZ;
    t.valid=true;t.locked=true;
    obs.frequency_hz=RX_CARRIER_HZ;
    obs.tuning_word=RX_DdsTuningWord(RX_CARRIER_HZ,RX_DDS_MCLK_HZ);

    /* A phase spike, a single frequency spike and alternating changes must
       not switch bandwidth. Three matching frequency observations must. */
    const double offsets[]={0,0,11,0,11,-11,11,11,11};
    const unsigned expected_batches[]={0,0,1,0,1,1,1,2,3};
    for(unsigned i=0;i<sizeof offsets/sizeof offsets[0];++i) {
        obs.midpoint_tick+=RX_TIMER_HZ/100U;
        t.carrier_tick=obs.midpoint_tick;
        t.carrier_hz=RX_CARRIER_HZ+offsets[i];
        t.carrier_phase=i==1U?0.88:0.0;
        assert(RX_DdsLoopUpdate(&d,&t,&obs,obs.midpoint_tick+RX_TIMER_HZ/2000U));
        assert(d.locked);
        assert(d.narrow_tracking==(i<8U));
        assert(d.narrow_movement_count==expected_batches[i]);
    }

    /* Real phase lock loss must still be reported with narrow retention. */
    d.filtered_target_hz=RX_CARRIER_HZ;
    d.narrow_tracking=true;
    t.carrier_hz=RX_CARRIER_HZ;
    t.carrier_phase=1.2;
    for(unsigned i=0;i<3U;++i) {
        obs.midpoint_tick+=RX_TIMER_HZ/100U;
        t.carrier_tick=obs.midpoint_tick;
        assert(RX_DdsLoopUpdate(&d,&t,&obs,obs.midpoint_tick+RX_TIMER_HZ/2000U));
        assert(d.locked==(i<2U));
    }
    assert(!d.narrow_tracking);
    puts("DDS narrow retention: ignores isolated phase/frequency spikes, exits on confirmed motion or loss of lock");
}

static void dds_phase_acquisition_and_tuning_limit(void)
{
    RxDdsLoop d;RX_DdsLoopReset(&d);
    RxTracking t;RX_TrackingReset(&t);
    RxFeedbackObservation obs={0};
    t.valid=true;t.locked=true;
    obs.frequency_hz=RX_CARRIER_HZ;
    obs.tuning_word=RX_DdsTuningWord(RX_CARRIER_HZ,RX_DDS_MCLK_HZ);

    const double phases[]={0.80,-0.81,0.80,0.82,0.79,0.81};
    for(unsigned i=0;i<sizeof phases/sizeof phases[0];++i) {
        obs.midpoint_tick+=RX_TIMER_HZ/100U;
        t.carrier_tick=obs.midpoint_tick;
        t.carrier_phase=phases[i];
        assert(RX_DdsLoopUpdate(&d,&t,&obs,obs.midpoint_tick+RX_TIMER_HZ/2000U));
        if(i==4U) {
            double adjustment=d.phase_steps*RX_TWO_PI/4096.0;
            assert(adjustment>0.74&&adjustment<0.751);
            assert(fabs(d.control_phase_rad)<0.06);
        } else assert(d.phase_steps==0);
    }
    assert(d.phase_adjusted&&!d.locked);

    uint32_t applied=obs.tuning_word;
    d.narrow_tracking=true;
    d.requested_hz=RX_CARRIER_HZ+200.0;
    assert(RX_DdsLoopTuningWord(&d,applied)==applied+2U);
    d.requested_hz=RX_CARRIER_HZ-200.0;
    assert(RX_DdsLoopTuningWord(&d,applied)==applied-2U);
    d.narrow_tracking=false;
    assert(RX_DdsLoopTuningWord(&d,applied)==RX_DdsTuningWord(d.requested_hz,d.mclk_hz));
    puts("DDS phase acquisition: rejects isolated errors, applies one bounded correction, limits narrow FTW changes");
}

static double trace_cycles(const RxDdsWordHistory *h,double duration,double mclk)
{
    double cycles=0.0,last=0.0;
    uint32_t word=h->initial_word;
    for(unsigned i=0;i<h->count;++i) {
        double event=(double)(uint32_t)(h->events[i].tick-h->start_tick)/RX_TIMER_HZ;
        if(event>duration)break;
        cycles+=(event-last)*word;last=event;word=h->events[i].word;
    }
    return (cycles+(duration-last)*word)*mclk/268435456.0;
}

static void ramp_history_unit(void)
{
    const uint32_t base=0xfffffff0U;
    RxDdsWordHistory h;
    RX_DdsHistoryStart(&h,base,100U);
    assert(RX_DdsHistoryAppend(&h,base+100U,101U));
    assert(RX_DdsHistoryAppend(&h,base+250U,98U));
    RxDdsHistoryCursor c;
    RX_DdsHistoryCursorInit(&c,&h);
    assert(RX_DdsHistoryAdvance(&c,&h,base+150U));
    assert(c.word_ticks==100U*100U+101U*50U && c.word==101U);
    assert(RX_DdsHistoryAdvance(&c,&h,base+400U));
    assert(c.word_ticks==100U*100U+101U*150U+98U*150U && c.word==98U);
    assert(!RX_DdsHistoryAdvance(&c,&h,base+399U));
    assert(!RX_DdsHistoryAppend(&h,base+249U,100U)&&h.overflow);
    RX_DdsHistoryStart(&h,base,100U);
    for(unsigned i=0;i<RX_DDS_HISTORY_CAPACITY;++i)
        assert(RX_DdsHistoryAppend(&h,base+i+1U,101U));
    assert(!RX_DdsHistoryAppend(&h,base+RX_DDS_HISTORY_CAPACITY+1U,100U));

    RxDdsRampPlan p={base,RX_CARRIER_HZ,1000.0,RX_DDS_MCLK_HZ};
    assert(RX_DdsRampWordAt(&p,base)==RX_DdsTuningWord(
            RX_CARRIER_HZ+1000.0*0.5*RX_DDS_RAMP_PERIOD_TICKS/RX_TIMER_HZ,RX_DDS_MCLK_HZ));
    assert(RX_DdsRampWordAt(&p,base+RX_DDS_RAMP_MAX_AGE_TICKS+1U)==0U);
    puts("DDS ramp history: exact integrated words, wrap, order/overflow and stale-plan rejection");
}

static void trace_edges(const RxDdsWordHistory *h,double time,double out_cycles,
                        double mclk,uint32_t origin,unsigned count,uint32_t *timestamps)
{
    double segment_time=time,segment_phase=out_cycles;
    uint32_t word=h->initial_word;
    unsigned event=0U;
    const double first_phase=ceil(out_cycles);
    for(unsigned i=0;i<count;++i) {
        const double target=first_phase+i*RX_FEEDBACK_DIV;
        while(event<h->count) {
            const double end=time+(double)(uint32_t)(h->events[event].tick-h->start_tick)/RX_TIMER_HZ;
            const double end_phase=segment_phase+(end-segment_time)*word*mclk/268435456.0;
            if(target<=end_phase)break;
            segment_time=end;segment_phase=end_phase;word=h->events[event++].word;
        }
        const double f=word*mclk/268435456.0;
        const double ideal=segment_time+(target-segment_phase)/f;
        const double quantized=ceil(ideal*mclk)/mclk;
        timestamps[i]=origin+(uint32_t)llround(quantized*RX_TIMER_HZ);
    }
}

static void dds_trace(const char *name,double fm_start,bool noisier,int direction,double ppm,double phase0)
{
    RxDdsLoop d;RX_DdsLoopReset(&d);
    RxTracking t;RX_TrackingReset(&t);
    const double actual_mclk=75000000.0*(1.0+ppm/1e6);
    const uint32_t origin=0xffff0000U;
    double out_cycles=0.61, time=0.0;
    uint32_t ftw=RX_DdsTuningWord(4000000.0,d.mclk_hz);
    bool ramp_on=false;
    RxDdsRampPlan ramp={0};
    uint32_t next_ramp_tick=0U;
    unsigned ramp_batches=0,ramp_writes=0;
    unsigned ramp_sequence=0;
    static uint32_t timestamps[RX_FEEDBACK_EDGES];
    unsigned locked=0,word_writes=0,trim_batches=0,trim_limited=0,fast_batches=0,settled_short=0;
    unsigned narrow_before_sweep=0,wide_after_sweep=0;
    double sum_error=0.0,sum_phase=0.0,max_error=0.0,max_fit_error=0.0;
    double switch_peak=0.0;
    double first_lock_time=INFINITY;
    double largest_trim_step=0.0,largest_word_step_hz=0.0;
    double between_sum=0.0,between_sum2=0.0,between_peak=0.0;
    unsigned between_count=0;
    double minimum_phase=10.0,maximum_phase=-10.0;
    const bool continuous_fm=fm_start==0.0;
    unsigned recorded=0;
    /* Both FM builds cover the same 32-second window, including both
       turning points and both slopes. The fast build takes more samples. */
    for(unsigned i=0;continuous_fm?time<34.0:i<1000U;++i) {
        double f=actual_mclk*ftw/268435456.0;
        const unsigned count=RX_DdsLoopFeedbackCount(&d,&t);
        const bool fast=count<RX_FEEDBACK_EDGES;
        double saved_capture_time=(RX_FEEDBACK_EDGES-count)*RX_FEEDBACK_DIV/f;
        double now=time+0.015+0.004*(i%3)/2.0+(noisier&&i%7==0?0.008:0.0)-saved_capture_time;
        uint32_t tick=origin+(uint32_t)llround(now*RX_TIMER_HZ);
        const uint32_t start_tick=origin+(uint32_t)llround(time*RX_TIMER_HZ);
        const bool record=continuous_fm?(now>=2.0&&now<34.0):i>100U;
        RxDdsWordHistory history;
        RX_DdsHistoryStart(&history,start_tick,ftw);
        uint32_t end_word=ftw;
        if(ramp_on) {
            for(;;) {
                /* Add variable timer-service latency in the noisy model.
                   The feedback knows the real application time, not just
                   the nominal compare deadline. */
                const uint32_t lag=noisier?(8U+(ramp_sequence*37U)%71U)
                                   *(RX_TIMER_HZ/1000000U):0U;
                const uint32_t applied=next_ramp_tick+lag;
                if((int32_t)(tick-applied)<0)break;
                uint32_t word=RX_DdsRampWordAt(&ramp,applied);
                assert(word);
                if(word!=end_word) {
                    assert(RX_DdsHistoryAppend(&history,applied,word));
                    end_word=word;
                }
                next_ramp_tick+=RX_DDS_RAMP_PERIOD_TICKS;
                ++ramp_sequence;
            }
            trace_edges(&history,time,out_cycles,actual_mclk,origin,count,timestamps);
        } else {
            double first=time+(ceil(out_cycles)-out_cycles)/f;
            for(unsigned edge=0;edge<count;++edge) {
                double ideal=first+edge*RX_FEEDBACK_DIV/f;
                double quantized=ceil(ideal*actual_mclk)/actual_mclk;
                timestamps[edge]=origin+(uint32_t)llround(quantized*RX_TIMER_HZ);
            }
        }
        RxFeedbackObservation feedback;
        if(ramp_on) {
            assert(RX_FeedbackAnalyzeVariable(timestamps,count,&history,tick,&feedback));
            assert(feedback.tuning_word==end_word&&feedback.variable_word);
        } else assert(RX_FeedbackAnalyze(timestamps,count,ftw,&feedback));
        double fit_error=fabs(feedback.frequency_hz-actual_mclk*end_word/268435456.0);
        if(fit_error>max_fit_error)max_fit_error=fit_error;
        /* Standalone tests retain a slow-DSP stress case. In the switch
           case the recent sample midpoint uses the measured board latency. */
        double center=isfinite(fm_start)&&fm_start>0.0?now-0.006:time+0.0005;
        uint32_t center_tick=origin+(uint32_t)llround(center*RX_TIMER_HZ);
        RxObservation o={0};
        o.delay_samples=0;
        double sweep_time=fmax(0.0,center-fm_start);
        /* A noisy frequency estimate is not actual modulation. Add a
           periodic readout bias and isolated phase outliers. */
        double coarse_bias=noisier?3.0*sin(RX_TWO_PI*0.65*center):0.0;
        double glitch=noisier&&i%29==0?0.35*(i%2?1.0:-1.0):0.0;
        o.frequency_hz=(float)(3999868.0+direction*5000.0*sin(phase0+0.2*sweep_time)+1.5*sin(i*0.73)+coarse_bias);
        o.phase_rad=(float)RX_WrapSigned(RX_TWO_PI*input_cycles(center,fm_start,direction,phase0)+0.03*sin(i*1.7)+glitch,RX_TWO_PI);
        o.coherence=0.99f;
        RX_TrackingAccept(&t,center_tick-(RX_FRAME_SAMPLES-1U)*RX_SAMPLE_TICKS/2U,&o);
        double prior_trim_hz=d.wide_trim_hz;
        bool prior_wide_trim=d.wide_trim_active;
        assert(RX_DdsLoopUpdate(&d,&t,&feedback,tick));
        if(d.locked && t.locked && !isfinite(first_lock_time))first_lock_time=now;
#ifdef RX_TRACE_TRANSITION
        if(fm_start>0.0&&isfinite(fm_start)&&fabs(now-fm_start)<0.26)
            printf("switch %.3f phase %+.3f control %+.3f base %+.2f cmd %+.2f I %+.2f narrow %d locked %d bad %u\n",
                   now-fm_start,d.phase_error_rad,d.control_phase_rad,d.filtered_target_hz-3999868.0,
                   d.requested_hz-3999868.0,d.frequency_bias_hz,d.narrow_tracking,d.locked,d.bad);
#endif
        if(center<fm_start&&d.narrow_tracking)++narrow_before_sweep;
        if(center>fm_start+0.08&&d.locked&&!d.narrow_tracking)++wide_after_sweep;
        if(record && continuous_fm) {
            /* Check phase inside each FTW hold too, not just where measured
               error drives the updates. Three interior sample times. */
            for(unsigned j=1;j<4U;++j) {
                double dt=(now-time)*j/4.0;
                double e=RX_WrapSigned(RX_TWO_PI*(input_cycles(time+dt,fm_start,direction,phase0)-
                                                  out_cycles-(ramp_on?trace_cycles(&history,dt,actual_mclk):f*dt)),RX_TWO_PI);
                between_sum+=e;
                between_sum2+=e*e;
                between_peak=fmax(between_peak,fabs(e));
                ++between_count;
            }
        }
        out_cycles+=(ramp_on?trace_cycles(&history,now-time,actual_mclk):f*(now-time))+
                    d.phase_steps/4096.0;time=now;
        const bool prior_ramp_on=ramp_on;
        ramp_on=RX_DdsLoopRampPlan(&d,&ramp);
        if(ramp_on&&!prior_ramp_on)next_ramp_tick=tick+RX_TIMER_HZ/100000U;
        uint32_t next_ftw=ramp_on?end_word:RX_DdsLoopTuningWord(&d,end_word);
        if(record) {
            ++recorded;
            if(d.locked)++locked;
            if(fast)++fast_batches;
            if(count<RX_FEEDBACK_SWEEP_EDGES)++settled_short;
            if(prior_ramp_on) {
                ++ramp_batches;
                ramp_writes+=history.count;
            }
            if(next_ftw!=ftw)++word_writes;
            if(d.wide_trim_active&&prior_wide_trim) {
                ++trim_batches;
                double trim_step=fabs(d.wide_trim_hz-prior_trim_hz);
                if(trim_step>=RX_DDS_WIDE_TRIM_STEP_HZ-1e-6)++trim_limited;
                largest_trim_step=fmax(largest_trim_step,trim_step);
                largest_word_step_hz=fmax(largest_word_step_hz,
                                          fabs((double)next_ftw-ftw)*actual_mclk/268435456.0);
            }
            /* A fixed phase offset from the DDS output pipeline is allowed. */
            double true_error=RX_WrapSigned(RX_TWO_PI*(input_cycles(now,fm_start,direction,phase0)-out_cycles),RX_TWO_PI);
            sum_error+=true_error*true_error;
            sum_phase+=true_error;
            minimum_phase=fmin(minimum_phase,true_error);
            maximum_phase=fmax(maximum_phase,true_error);
            if(isfinite(fm_start)&&fm_start>0.0&&now>=fm_start&&now<fm_start+0.5)
                switch_peak=fmax(switch_peak,fabs(true_error));
            else
                max_error=fmax(max_error,fabs(true_error));
        }
        ftw=next_ftw;
        if(i%200U==199U) printf("  batch %u error %.3f rad f_delta %.2f Hz mclk %.1f lock %d\n",i+1U,d.phase_error_rad,d.measured_hz-t.carrier_hz,d.mclk_hz,d.locked);
    }
    assert(recorded>0U);
    double mean_phase=sum_phase/recorded;
    double jitter=sqrt(fmax(0.0,sum_error/recorded-mean_phase*mean_phase));
    printf("DDS %s model: mclk %.1f (true %.1f), locked %u/%u, phase mean %.3f rad, jitter RMS %.3f rad p-p %.3f rad, fit max error %.3f Hz\n",
           name,d.mclk_hz,actual_mclk,locked,recorded,mean_phase,jitter,maximum_phase-minimum_phase,max_fit_error);
    printf("DDS %s metrics: FTW writes %u/%u, short feedback %u/%u\n",name,word_writes,recorded,fast_batches,recorded);
    if(continuous_fm) printf("DDS %s first lock (ideal observation model) %.3f s\n",name,first_lock_time);
    if(settled_short>0) printf("DDS %s settled-short feedback %u/%u\n",name,settled_short,recorded);
    if(ramp_batches>0) printf("DDS %s scheduled feedback %u/%u, timed FTW writes %u\n",
                              name,ramp_batches,recorded,ramp_writes);
    if(between_count>0U) {
        double mean=between_sum/between_count;
        printf("DDS %s between updates: RMS %.3f rad, absolute peak %.3f rad\n",
               name,sqrt(fmax(0.0,between_sum2/between_count-mean*mean)),between_peak);
    }
    if(trim_batches>0U) {
        printf("DDS %s bounded trim: limit reached %u/%u batches, max trim step %.3f Hz, max total step %.2f Hz\n",
               name,trim_limited,trim_batches,largest_trim_step,largest_word_step_hz);
        assert(largest_trim_step<=RX_DDS_WIDE_TRIM_STEP_HZ+1e-6);
    }
    fflush(stdout);
    assert(fabs(d.mclk_hz-actual_mclk)<30.0);
    assert(max_fit_error<14.0);
    assert(locked>850U);
    if(!isfinite(fm_start)) {
        assert(fast_batches==0U);
        assert(ramp_batches==0U && ramp_writes==0U);
        assert(max_error<0.7);
        assert(jitter<(noisier?(RX_DDS_NARROW_PI?0.06:0.40):0.03));
        assert(narrow_before_sweep>850U);
    } else if(fm_start>0.0) {
        printf("Fixed-to-FM transient peak %.3f rad, settled peak %.3f rad, lock retained %u/899\n",
               switch_peak,max_error,locked);
        fflush(stdout);
        assert(locked==899U);
        assert(narrow_before_sweep>150U);
        assert(wide_after_sweep>500U);
        assert(max_error<0.7);
    } else {
        assert(first_lock_time<5.0);
        assert(100U*locked>=99U*recorded);
        if(RX_DDS_WIDE_FAST_FEEDBACK) assert(100U*fast_batches>=97U*recorded);
        if(RX_DDS_WIDE_TRIM && RX_DDS_WIDE_FAST_FEEDBACK && RX_FEEDBACK_FAST_EDGES<RX_FEEDBACK_SWEEP_EDGES)
            assert(100U*settled_short>=95U*recorded);
        if(RX_DDS_RAMP_SCHEDULE&&RX_DDS_PREDICTIVE)
            assert(100U*ramp_batches>=95U*recorded && ramp_writes>2U*recorded);
        if(!noisier) {
            assert(max_error<0.7);
            if(RX_DDS_WIDE_TRIM) {
                assert(100U*trim_batches>=97U*recorded);
                assert(largest_word_step_hz>10.0);
            }
        }
    }
    timestamps[10]+=400U;
    RxFeedbackObservation invalid;
    assert(!RX_FeedbackAnalyze(timestamps,RX_FEEDBACK_EDGES,ftw,&invalid));
    assert(!RX_FeedbackAnalyze(timestamps,RX_FEEDBACK_FAST_EDGES,ftw,&invalid));
}

int main(void)
{
    code_trace(100);code_trace(-100);
    feedback_quantization();
    feedback_staging();
    ramp_history_unit();
    dds_narrow_hysteresis();
    dds_narrow_rejects_isolated_noise();
    dds_phase_acquisition_and_tuning_limit();
    dds_trace("fixed",INFINITY,false,1,35.0,0.0);
    dds_trace("fixed / estimate bias and phase outliers",INFINITY,true,1,35.0,0.0);
    dds_trace("FM",0.0,false,1,35.0,0.0);
    dds_trace("FM / estimate bias and phase outliers",0.0,true,1,35.0,0.0);
    dds_trace("FM / different crystal -45ppm",0.0,false,-1,-45.0,0.0);
    dds_trace("FM starts at upper peak",0.0,false,1,35.0,RX_PI/2.0);
    dds_trace("FM starts at lower peak",0.0,false,1,35.0,3.0*RX_PI/2.0);
    dds_trace("fixed to rising FM",4.0,false,1,35.0,0.0);
    dds_trace("fixed to falling FM",4.0,false,-1,35.0,0.0);
    puts("PASS: code-rate tracking, 32-bit timer wrap, ROM edge scheduling, DDS MCLK feedback and FM phase loop");
    return 0;
}
