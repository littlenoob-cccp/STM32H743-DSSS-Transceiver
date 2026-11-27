#include "rx_tracking.h"
#include "pn1000.h"
#include <math.h>
#include <string.h>

static double clamp(double x, double lo, double hi) { return x<lo?lo:(x>hi?hi:x); }

void RX_TrackingReset(RxTracking *t)
{
    memset(t,0,sizeof *t);
    t->code.period_ticks=RX_FRAME_TICKS;
    t->carrier_hz=RX_CARRIER_HZ;
}

float RX_TrackingDelayAt(const RxTracking *t, uint32_t tick)
{
    double dt=(int32_t)(tick-t->code.ref_tick);
    return (float)(RX_Wrap(t->code.delay_ticks-dt,t->code.period_ticks)/RX_SAMPLE_TICKS);
}

double RX_TrackingPhaseAt(const RxTracking *t, uint32_t tick)
{
    double sec=(double)(int32_t)(tick-t->carrier_tick)/RX_TIMER_HZ;
    double cycles=(t->carrier_hz+0.5*t->carrier_slew_hz_s*sec)*sec;
    return RX_WrapSigned(t->carrier_phase+RX_TWO_PI*cycles,RX_TWO_PI);
}

void RX_TrackingAccept(RxTracking *t, uint32_t tick, const RxObservation *o)
{
    double measured_delay=(double)o->delay_samples*RX_SAMPLE_TICKS;
    uint32_t carrier_tick=tick+(RX_FRAME_SAMPLES-1U)*RX_SAMPLE_TICKS/2U;
    if(!t->valid) {
        t->code=(RxCodeModel){tick,measured_delay,RX_FRAME_TICKS};
        t->carrier_tick=carrier_tick;
        t->carrier_phase=o->phase_rad;
        t->carrier_hz=o->frequency_hz;
        t->carrier_coarse_hz=o->frequency_hz;
        t->valid=true;
        t->good=1;
        t->bad=0;
        return;
    }
    double dt=(int32_t)(tick-t->code.ref_tick);
    double p=t->code.period_ticks;
    double pred=RX_Wrap(t->code.delay_ticks-dt,p);
    double e=RX_WrapSigned(measured_delay-pred,p);
    double periods=fmax(1.0,dt/p);
    t->code_error_ticks=e;
    /* Second-order code loop: correct phase, then slowly adapt chip rate. */
    t->code.period_ticks=clamp(p+0.04*e/periods,RX_FRAME_TICKS*0.9997,RX_FRAME_TICKS*1.0003);
    t->code.delay_ticks=RX_Wrap(pred+0.65*e,t->code.period_ticks);
    t->code.ref_tick=tick;

    double prev_hz=t->carrier_hz;
    double sec=(double)(int32_t)(carrier_tick-t->carrier_tick)/RX_TIMER_HZ;
    double coarse=o->frequency_hz;
    double f=coarse;
    double predicted=RX_TrackingPhaseAt(t,carrier_tick);
    if(sec>0.0&&sec<0.050) {
        /* Use both coarse midpoint frequencies when unwrapping phase over
           the actual frame interval, including skipped ADC frames. */
        predicted=RX_WrapSigned(t->carrier_phase+RX_PI*(prev_hz+coarse)*sec,RX_TWO_PI);
    }
    double pe=RX_WrapSigned((double)o->phase_rad-predicted,RX_TWO_PI);
    t->carrier_error_rad=pe;
    if(sec>0.0&&sec<0.050) {
        /* The squaring FLL supplies the coarse frequency; the integrated
           phase residual improves it without relying on a single frame. */
        double correction=pe/(RX_TWO_PI*sec);
        double change=coarse-t->carrier_coarse_hz;
        double slew=clamp(change/sec,-1800.0,1800.0);
        /* A clear frequency ramp at the mode switch needs the current
           slope immediately. Small frame-to-frame noise still averages. */
        double slew_residual=change-t->carrier_slew_hz_s*sec;
        double alpha=fabs(slew_residual)>4.0?0.85:fmin(0.35,sec/0.06);
        t->carrier_slew_hz_s+=alpha*(slew-t->carrier_slew_hz_s);
        double fine=0.5*(prev_hz+coarse)+correction+
                    0.5*t->carrier_slew_hz_s*sec;
        double weight=clamp(sec/0.015,0.15,0.90);
        if(fabs(fine-coarse)<80.0) f=weight*fine+(1.0-weight)*coarse;
    } else {
        t->carrier_slew_hz_s=0.0;
    }
    t->carrier_coarse_hz=coarse;
    t->carrier_hz=clamp(f,RX_CARRIER_HZ-RX_FREQ_SEARCH_HZ,
                                             RX_CARRIER_HZ+RX_FREQ_SEARCH_HZ);
    t->carrier_phase=RX_WrapSigned(predicted+0.85*pe,RX_TWO_PI);
    t->carrier_tick=carrier_tick;
    t->bad=0;
    if(t->good<1000U) ++t->good;
    t->locked=t->good>=RX_LOCK_GOOD_FRAMES;
}

void RX_TrackingReject(RxTracking *t)
{
    t->good=0;
    if(++t->bad>=RX_LOCK_BAD_FRAMES) RX_TrackingReset(t);
}

uint16_t RX_CodeFollowingTransition(uint16_t chip)
{
    uint8_t current=F_PN1000[chip];
    do { chip=(uint16_t)((chip+1U)%RX_CODE_CHIPS); } while(F_PN1000[chip]==current);
    return chip;
}

uint32_t RX_CodeFirstEdge(const RxCodeModel *m, uint32_t after, uint16_t *chip)
{
    double base=(int32_t)(m->ref_tick-after)+m->delay_ticks+RX_CODE_CAL_TICKS;
    double best=m->period_ticks+1.0;
    for(unsigned j=0;j<RX_CODE_CHIPS;++j) {
        if(F_PN1000[j]==F_PN1000[(j+RX_CODE_CHIPS-1U)%RX_CODE_CHIPS]) continue;
        double dt=RX_Wrap(base+j*m->period_ticks/RX_CODE_CHIPS,m->period_ticks);
        if(dt<1.0)dt+=m->period_ticks;
        if(dt<best) { best=dt; *chip=(uint16_t)j; }
    }
    return after+(uint32_t)llround(best);
}

uint32_t RX_CodeNextEdge(const RxCodeModel *m, uint32_t last_tick, uint16_t previous_chip,
                         uint16_t next_chip)
{
    unsigned chips=(next_chip+RX_CODE_CHIPS-previous_chip)%RX_CODE_CHIPS;
    if(!chips) chips=RX_CODE_CHIPS;
    double interval=chips*m->period_ticks/RX_CODE_CHIPS;
    uint32_t nominal=last_tick+(uint32_t)(interval+0.5);
    double rel=(int32_t)(nominal-m->ref_tick);
    double base=m->delay_ticks+next_chip*m->period_ticks/RX_CODE_CHIPS+RX_CODE_CAL_TICKS;
    double correction=base-rel;
    double cycles=correction/m->period_ticks;
    int32_t nearest=(int32_t)(cycles+(cycles>=0.0?0.5:-0.5));
    correction-=nearest*m->period_ticks;
    /* Preserve monotonic compare deadlines even during loop correction. */
    correction=clamp(correction,-40.0,40.0);
    return nominal+(int32_t)(correction+(correction>=0.0?0.5:-0.5));
}

bool RX_FeedbackAnalyze(const uint32_t *timestamps,unsigned n,
                        uint32_t ftw,RxFeedbackObservation *o)
{
    if(!ftw || (n!=RX_FEEDBACK_EDGES && n!=RX_FEEDBACK_SWEEP_EDGES &&
                n!=RX_FEEDBACK_FAST_EDGES)) return false;
    const uint32_t expected=(uint32_t)(RX_FEEDBACK_DIV*RX_TIMER_HZ/RX_CARRIER_HZ);
    const uint32_t tolerance=expected/12U;
    uint32_t origin=timestamps[0],prev=origin;
    uint64_t sum=0,cross=0;
    for(unsigned i=1;i<n;++i) {
        uint32_t tick=timestamps[i];
        uint32_t interval=tick-prev;
        if(interval<expected-tolerance||interval>expected+tolerance)return false;
        uint32_t relative=tick-origin;
        sum+=relative;
        cross+=(uint64_t)i*relative;
        prev=tick;
    }
    /* Least-squares fit to every captured edge, including the DDS MCLK
       quantization pattern. Centered integer sums avoid timer-wrap and
       endpoint sensitivity. The fitted center is an integer DDS cycle. */
    const double mean_index=(n-1U)*0.5;
    const double divisor=(double)n*((double)n*n-1.0)/12.0;
    double interval=((double)cross-mean_index*(double)sum)/divisor;
    double midpoint=(double)sum/n;
    uint32_t rounded=(uint32_t)(midpoint+0.5);
    o->midpoint_tick=origin+rounded;
    o->midpoint_fraction=midpoint-rounded;
    o->frequency_hz=(double)RX_FEEDBACK_DIV*RX_TIMER_HZ/interval;
    o->tuning_word=ftw;
    o->sample_count=n;
    o->variable_word=false;
    o->evaluated_tick=0U;
    o->word_ticks_from_center=0.0;
    return isfinite(o->frequency_hz)&&fabs(o->frequency_hz-RX_CARRIER_HZ)<20000.0;
}

bool RX_FeedbackAnalyzeVariable(const uint32_t *timestamps,unsigned n,
                        const RxDdsWordHistory *history,uint32_t evaluated_tick,
                        RxFeedbackObservation *o)
{
    if((n!=RX_FEEDBACK_EDGES&&n!=RX_FEEDBACK_SWEEP_EDGES&&n!=RX_FEEDBACK_FAST_EDGES)||
       history->overflow||(n&1U))return false;
    const uint32_t expected=(uint32_t)(RX_FEEDBACK_DIV*RX_TIMER_HZ/RX_CARRIER_HZ);
    const uint32_t tolerance=expected/12U,origin=timestamps[0];
    RxDdsHistoryCursor cursor;
    RX_DdsHistoryCursorInit(&cursor,history);
    if(!RX_DdsHistoryAdvance(&cursor,history,origin))return false;
    const uint64_t q0=cursor.word_ticks;
    uint64_t sum_time=0U;
    double sum_q=0.0,cross_q=0.0;
    uint32_t prev=origin;
    for(unsigned i=1U;i<n;++i) {
        const uint32_t tick=timestamps[i],interval=tick-prev;
        if(interval<expected-tolerance||interval>expected+tolerance||
           !RX_DdsHistoryAdvance(&cursor,history,tick))return false;
        const double q=(double)(cursor.word_ticks-q0);
        sum_q+=q;cross_q+=i*q;sum_time+=(uint32_t)(tick-origin);
        prev=tick;
    }
    if(!RX_DdsHistoryAdvance(&cursor,history,evaluated_tick)||
       cursor.next!=history->count)return false;
    const double mean_index=(n-1U)*0.5;
    const double divisor=(double)n*((double)n*n-1.0)/12.0;
    const double q_step=(cross_q-mean_index*sum_q)/divisor;
    if(!(q_step>0.0))return false;
    const double mclk=(double)RX_FEEDBACK_DIV*268435456.0*RX_TIMER_HZ/q_step;
    if(!isfinite(mclk)||fabs(mclk-RX_DDS_MCLK_HZ)>200000.0)return false;
    double midpoint=(double)sum_time/n;
    uint32_t rounded=(uint32_t)(midpoint+0.5);
    o->midpoint_tick=origin+rounded;o->midpoint_fraction=midpoint-rounded;
    o->frequency_hz=cursor.word*mclk/268435456.0;
    o->tuning_word=cursor.word;o->sample_count=n;
    o->variable_word=true;o->evaluated_tick=evaluated_tick;
    /* Mean edge index has integer RF phase for the /2 capture. In the
       integrated-word domain, that phase is at mean_q, not mean_time. */
    o->word_ticks_from_center=(double)(cursor.word_ticks-q0)-sum_q/n;
    return fabs(o->frequency_hz-RX_CARRIER_HZ)<20000.0;
}

void RX_DdsLoopReset(RxDdsLoop *d)
{
    memset(d,0,sizeof *d);
    d->mclk_hz=RX_DDS_MCLK_HZ;
    d->requested_hz=RX_CARRIER_HZ;
}

uint32_t RX_DdsTuningWord(double f, double mclk)
{
    if(!(mclk>0.0)) return 0;
    f=clamp(f,0.0,mclk/2.0);
    return (uint32_t)llround(268435456.0*f/mclk);
}

uint32_t RX_DdsLoopTuningWord(const RxDdsLoop *d, uint32_t applied_word)
{
    const uint32_t requested = RX_DdsTuningWord(d->requested_hz, d->mclk_hz);
    /* Limit individual frequency changes after fixed-carrier lock. Wide
       tracking keeps the original range and response to a frequency sweep. */
    const uint32_t max_step = 2U;
    if (d->narrow_tracking) {
        if (requested > applied_word && requested - applied_word > max_step)
            return applied_word + max_step;
        if (applied_word > requested && applied_word - requested > max_step)
            return applied_word - max_step;
    }
    return requested;
}

unsigned RX_DdsLoopFeedbackCount(const RxDdsLoop *d,const RxTracking *t)
{
    /* Keep the long observation in acquisition and fixed narrow lock.
       The first wide updates retain the proven 4.1 ms capture. */
    if (!RX_DDS_WIDE_FAST_FEEDBACK || !d->locked || !t->locked || d->narrow_tracking ||
        (fabs(t->carrier_hz-RX_CARRIER_HZ)<1500.0 && fabs(t->carrier_slew_hz_s)<240.0))
        return RX_FEEDBACK_EDGES;
    return d->wide_stable_batches>=6U?RX_FEEDBACK_FAST_EDGES:RX_FEEDBACK_SWEEP_EDGES;
}

bool RX_DdsLoopRampPlan(const RxDdsLoop *d,RxDdsRampPlan *plan)
{
    if(!RX_DDS_RAMP_SCHEDULE||!d->locked||d->narrow_tracking||!d->wide_predictive)
        return false;
    *plan=(RxDdsRampPlan){d->control_phase_tick,d->wide_input_hz+d->wide_trim_hz,
                          d->wide_slew_hz_s,d->mclk_hz};
    return true;
}

static void dds_acquire_phase(RxDdsLoop *d, const RxTracking *t, double frequency_error)
{
    if (d->locked || d->phase_adjusted || !t->locked ||
        fabs(t->carrier_hz - RX_CARRIER_HZ) > 1500.0 ||
        fabs(t->carrier_slew_hz_s) > 80.0 || fabs(frequency_error) > 8.0 ||
        fabs(d->phase_error_rad) < 0.5) {
        d->acquire_phase_count = 0;
        return;
    }

    /* A single noisy batch must not cause a real phase jump. Average only
       consistent circular observations, and use PHASE0 once per acquisition. */
    double residual = RX_WrapSigned(d->phase_error_rad - d->acquire_phase_rad, RX_TWO_PI);
    if (d->acquire_phase_count == 0 || fabs(residual) > 0.25) {
        d->acquire_phase_rad = d->phase_error_rad;
        d->acquire_phase_count = 1;
        return;
    }
    ++d->acquire_phase_count;
    d->acquire_phase_rad = RX_WrapSigned(d->acquire_phase_rad +
                              residual / d->acquire_phase_count, RX_TWO_PI);
    if (d->acquire_phase_count >= 3) {
        double correction = clamp(d->acquire_phase_rad, -0.75, 0.75);
        d->phase_steps = (int16_t)lround(correction * (4096.0 / RX_TWO_PI));
        d->phase_adjusted = true;
        d->acquire_phase_count = 0;
    }
}

static bool dds_invalid(RxDdsLoop *d)
{
    d->locked=false;d->good=0;d->bad=0;d->have_mid=false;
    d->narrow_tracking=false;
    d->wide_trim_active=false;
    d->wide_predictive=false;
    RX_PredictorReset(&d->predictor);
    d->wide_stable_batches=0;
    d->frequency_bias_hz=0.0;
    d->acquire_phase_count=0;
    d->narrow_movement_count=0;
    return false;
}

static bool dds_use_narrow(RxDdsLoop *d, const RxTracking *t, bool have_prior, double target_hz)
{
    if (!t->locked || !d->locked || !have_prior || fabs(target_hz - RX_CARRIER_HZ) >= 1500.0) {
        d->narrow_movement_count = 0;
        return false;
    }

    const double slew = t->carrier_slew_hz_s;
    const double offset = target_hz - d->filtered_target_hz;
    if (!d->narrow_tracking) {
        d->narrow_movement_count = 0;
        return fabs(slew) < 80.0 && fabs(offset) < 5.0 && fabs(d->phase_error_rad) < 0.7;
    }

    /* A strong ramp with a matching frequency offset exits immediately.
       This keeps the fixed-to-FM transition out of the slow loop. */
    if (fabs(slew) >= 240.0 && fabs(offset) >= 5.0 && slew * offset > 0.0) {
        d->narrow_movement_count = 0;
        return false;
    }

    /* Phase noise alone is not evidence of FM. Keep the existing lock-loss
       checks, but require three batches of smaller frequency movement in the
       same direction before switching to wide tracking. */
    if (fabs(slew) < 120.0 && fabs(offset) < 8.0) {
        d->narrow_movement_count = 0;
        return true;
    }
    const int8_t direction = (fabs(offset) >= 8.0 ? offset : slew) > 0.0 ? 1 : -1;
    if (d->narrow_movement_count == 0 || direction != d->narrow_movement_direction) {
        d->narrow_movement_count = 1;
        d->narrow_movement_direction = direction;
    } else {
        ++d->narrow_movement_count;
    }
    return d->narrow_movement_count < 3;
}

bool RX_DdsLoopUpdate(RxDdsLoop *d,const RxTracking *t,
                      const RxFeedbackObservation *feedback,uint32_t now)
{
    d->phase_steps = 0;
    double measured=feedback->frequency_hz;
    uint32_t ftw=feedback->tuning_word;
    if(!t->valid||!ftw||!isfinite(measured)||fabs(measured-RX_CARRIER_HZ)>20000.0)
        return dds_invalid(d);
    if(feedback->variable_word && feedback->evaluated_tick!=now)return dds_invalid(d);
    d->measured_hz=measured;
    /* Both input and output frequency are measured by TIM2, so its crystal
       error cancels when estimating the external DDS tuning-word scale. */
    double raw_mclk=measured*268435456.0/ftw;
    if(fabs(raw_mclk-RX_DDS_MCLK_HZ)>200000.0)return dds_invalid(d);
    uint32_t mid=feedback->midpoint_tick;
    double fraction=feedback->midpoint_fraction;
    double age=((double)(int32_t)(now-mid)-fraction)/RX_TIMER_HZ;
    double interval=d->have_mid?(double)(int32_t)(mid-d->last_mid_tick)/RX_TIMER_HZ:0.012;
    double mid_sec=((double)(int32_t)(mid-t->carrier_tick)+fraction)/RX_TIMER_HZ;
    if(age<0.0||age>0.050||interval<=0.0||interval>0.100||fabs(mid_sec)>0.050)
        return dds_invalid(d);
    bool have_prior=d->have_mid;
    const bool very_short=RX_DDS_FAST_CLOCK_FILTER && feedback->sample_count!=0U &&
                          feedback->sample_count<=3U*RX_FEEDBACK_EDGES/8U && have_prior;
    if (very_short) {
        /* Short fits still give a precise average phase, but the slope is
           noisier. Retain the MCLK scale learned from the long window. */
        d->mclk_hz+=0.01*clamp(raw_mclk-d->mclk_hz,-100.0,100.0);
    } else {
        d->mclk_hz=d->have_mid?0.92*d->mclk_hz+0.08*raw_mclk:raw_mclk;
    }
    d->last_mid_tick=mid;d->have_mid=true;
    /* Refer the detected carrier and the fitted DDS edges to the same
       midpoint, then predict phase at the impending frequency command. */
    double slew=t->carrier_slew_hz_s;
    double input_mid_hz=t->carrier_hz+slew*mid_sec;
    double frame_elapsed=mid_sec+age;
    double commanded_hz=d->mclk_hz*ftw/268435456.0;
    double output_hz=very_short?commanded_hz:0.85*commanded_hz+0.15*measured;
    double output_cycles=feedback->variable_word?
        feedback->word_ticks_from_center*(d->mclk_hz/(268435456.0*RX_TIMER_HZ)):
        output_hz*age;
    double input_cycles=(t->carrier_hz+0.5*slew*frame_elapsed)*frame_elapsed;
    d->phase_error_rad=RX_WrapSigned(t->carrier_phase+
                        RX_TWO_PI*(input_cycles-output_cycles),RX_TWO_PI);
    /* Use the wide loop during acquisition or frequency movement.
       After fixed-carrier lock, average frequency and phase observations
       before converting them into DDS frequency corrections. */
    double target_hz=input_mid_hz+slew*(age+0.5*interval);
    bool was_narrow=d->narrow_tracking;
    bool narrow=dds_use_narrow(d,t,have_prior,target_hz);
    double phase_input_hz=target_hz;
    if(!narrow)d->filtered_target_hz=target_hz;
    else {
        double alpha=interval/(0.30+interval);
        d->filtered_target_hz+=alpha*(target_hz-d->filtered_target_hz);
        /* Do not let a noisy coarse estimate feed back through the
           ADC-to-command phase extrapolation in the narrow phase loop. */
        phase_input_hz=d->filtered_target_hz;
        if (RX_DDS_NARROW_PI) {
            if (!was_narrow || d->narrow_base_hz <= 0.0)
                d->narrow_base_hz=d->filtered_target_hz;
            phase_input_hz=d->narrow_base_hz+d->frequency_bias_hz;
        }
        output_hz=commanded_hz;
        if(!feedback->variable_word)output_cycles=output_hz*age;
        input_cycles=phase_input_hz*frame_elapsed;
        d->phase_error_rad=RX_WrapSigned(t->carrier_phase+
                            RX_TWO_PI*(input_cycles-output_cycles),RX_TWO_PI);
    }
    double phase_elapsed=(double)(int32_t)(now-d->control_phase_tick)/RX_TIMER_HZ;
    bool continuing=narrow&&was_narrow&&phase_elapsed>0.0&&phase_elapsed<0.1;
    /* Do not soften acquisition or the first narrow-to-wide pull. Once
       stable, one phase outlier can be filtered; persistent errors still
       drop lock via the raw measurements below. */
    const bool wide_trim=RX_DDS_WIDE_TRIM && !narrow && !was_narrow && have_prior &&
                        d->locked && t->locked && d->bad<(d->wide_trim_active?2U:1U) &&
                        phase_elapsed>0.0 && phase_elapsed<0.040 &&
                        fabs(d->phase_error_rad)<(d->wide_trim_active?1.50:0.80);
    double wide_phase=d->phase_error_rad;
    d->wide_predictive=false;
    if (wide_trim) {
        const double observed_hz=t->carrier_hz+slew*frame_elapsed;
        if (d->wide_trim_active) {
            const double alpha_s=phase_elapsed/(RX_DDS_WIDE_SLEW_TAU_S+phase_elapsed);
            const double updated_slew=d->wide_slew_hz_s+
                                      alpha_s*(slew-d->wide_slew_hz_s);
            const double predicted_hz=d->wide_input_hz+
                                     0.5*(d->wide_slew_hz_s+updated_slew)*phase_elapsed;
            d->wide_input_hz=predicted_hz+RX_DDS_WIDE_FREQ_BLEND*(observed_hz-predicted_hz);
            d->wide_slew_hz_s=updated_slew;
            d->wide_period_s+=0.20*(phase_elapsed-d->wide_period_s);
        } else {
            d->wide_input_hz=observed_hz;
            d->wide_slew_hz_s=slew;
            d->wide_period_s=interval;
        }
        /* Evaluate the controlled phase with the same ramp model as the
           frequency command; preserve raw error for the lock detector. */
        double cycles=(d->wide_input_hz-0.5*d->wide_slew_hz_s*frame_elapsed)*frame_elapsed;
        wide_phase=RX_WrapSigned(t->carrier_phase+RX_TWO_PI*(cycles-output_cycles),
                                 RX_TWO_PI);
        if (RX_DDS_PREDICTIVE) {
            double coarse=t->carrier_coarse_hz;
            if(fabs(coarse-RX_CARRIER_HZ)>RX_FREQ_SEARCH_HZ)coarse=t->carrier_hz;
            double phase,freq,rate;
            if(RX_PredictorObserve(&d->predictor,t->carrier_tick,t->carrier_phase,coarse,slew) &&
               d->wide_stable_batches>=6U && d->predictor.observations>=6U &&
               RX_PredictorAt(&d->predictor,now,&phase,&freq,&rate)) {
                d->wide_input_hz=freq;
                d->wide_slew_hz_s=rate;
                wide_phase=RX_WrapSigned(phase-RX_TWO_PI*output_cycles,RX_TWO_PI);
                d->wide_predictive=true;
            }
        }
    } else if(RX_DDS_PREDICTIVE && d->predictor.valid) {
        RX_PredictorReset(&d->predictor);
    }
    if(continuing) {
        /* Predict the phase motion from the applied DDS word, then average
           only its circular measurement residual. This retains the
           response to real phase motion while rejecting timestamp noise. */
        double predicted=d->control_phase_rad+
                         RX_TWO_PI*(phase_input_hz-output_hz)*phase_elapsed;
        double residual=RX_WrapSigned(d->phase_error_rad-predicted,RX_TWO_PI);
        /* Bound the influence of a single noisy phase measurement. The
           lock-loss state machine still sees the unmodified phase error. */
        if (RX_DDS_NARROW_PI) residual=clamp(residual,-0.20,0.20);
        double alpha=phase_elapsed/((RX_DDS_NARROW_PI?0.045:0.060)+phase_elapsed);
        d->control_phase_rad=RX_WrapSigned(predicted+alpha*residual,RX_TWO_PI);
    } else if (wide_trim && d->wide_trim_active) {
        /* Leave the ramp feedforward live. Only smooth the phase error
           that contributes the small trim around that prediction. */
        const double delta=RX_WrapSigned(wide_phase-d->control_phase_rad,RX_TWO_PI);
        const double alpha=phase_elapsed/(0.005+phase_elapsed);
        d->control_phase_rad=RX_WrapSigned(d->control_phase_rad+
                                         alpha*clamp(delta,-0.40,0.40),RX_TWO_PI);
    } else {
        d->control_phase_rad=d->phase_error_rad;
    }
    d->control_phase_tick=now;
    d->narrow_tracking=narrow;
    dds_acquire_phase(d, t, measured - input_mid_hz);
    if (d->phase_steps != 0) {
        /* The pending PHASE0 write will do this part of the correction.
           Do not also ask the frequency loop to correct the same error. */
        double applied_phase = d->phase_steps * (RX_TWO_PI / 4096.0);
        d->control_phase_rad = RX_WrapSigned(d->control_phase_rad - applied_phase, RX_TWO_PI);
    }
    double command_base = d->filtered_target_hz;
    if (wide_trim) {
        /* Forecast to the middle of the coming FTW hold, not to a point
           that jumps around with the last batch's processing latency. */
        command_base=d->wide_input_hz+0.5*d->wide_slew_hz_s*d->wide_period_s;
        if(RX_DDS_RAMP_SCHEDULE && d->wide_predictive)
            command_base=d->wide_input_hz+0.5*d->wide_slew_hz_s*
                         ((double)RX_DDS_RAMP_PERIOD_TICKS/RX_TIMER_HZ);
    }
    double gain=narrow?fmin(1.1,0.016/interval):fmin(30.0,0.085/interval);
    double integral_gain=narrow?fmin(0.25,0.0008/interval):fmin(3.0,0.006/interval);
    if (RX_DDS_NARROW_PI && narrow) {
        /* Use the coarse estimate to seed the narrow PLL, not as a
           per-batch frequency command. After handoff the phase PI alone
           steers DDS. Integrate over wall time, not per callback. */
        command_base=d->narrow_base_hz;
        gain=1.50;
        integral_gain=2.00*(continuing?phase_elapsed:interval);
    }
    double proportional_hz=gain*d->control_phase_rad;
    if (RX_DDS_NARROW_PI && was_narrow && !narrow && t->locked && d->locked &&
        fabs(slew)>=240.0 && slew*d->phase_error_rad>0.0) {
        /* A confirmed ramp can outrun the narrow loop during the final
           batch. Give only the first wide update a bounded extra pull. */
        proportional_hz+=clamp(0.10*proportional_hz,-1.5,1.5);
    }
    d->frequency_bias_hz=clamp(d->frequency_bias_hz+
                             (wide_trim?12.0*phase_elapsed:integral_gain)*d->control_phase_rad,
                             -100.0,100.0);
    double trim_hz=proportional_hz+d->frequency_bias_hz;
    if (wide_trim && d->wide_trim_active) {
        /* Limit the correction, not the total FTW step: a genuine ramp
           can still require roughly 15–20 Hz per update. */
        trim_hz=d->wide_trim_hz+clamp(trim_hz-d->wide_trim_hz,
                                     -RX_DDS_WIDE_TRIM_STEP_HZ,RX_DDS_WIDE_TRIM_STEP_HZ);
    }
    d->wide_trim_hz=trim_hz;
    d->wide_trim_active=wide_trim;
    d->requested_hz=clamp(command_base+trim_hz,
                           RX_CARRIER_HZ-10000.0,RX_CARRIER_HZ+10000.0);
    if(!t->locked) {d->good=0;d->bad=0;d->locked=false;}
    else if(d->locked) {
        if(fabs(d->phase_error_rad)>0.9||fabs(measured-input_mid_hz)>150.0) {
            if(++d->bad>=3U) {d->locked=false;d->good=0;}
        } else d->bad=0;
    } else if(fabs(d->phase_error_rad)<0.5&&fabs(measured-input_mid_hz)<80.0) {
        if(++d->good>=5U) {d->locked=true;d->bad=0;}
    } else d->good=0;
    if(!d->locked) {
        d->narrow_tracking=false;
        d->wide_trim_active=false;
        d->wide_predictive=false;
        RX_PredictorReset(&d->predictor);
        d->narrow_movement_count=0;
    }
    /* Only shorten again once the wide phase controller has settled.
       Hold the selection across isolated spikes; loss of lock cancels it. */
    if(!d->locked || !t->locked || d->narrow_tracking) d->wide_stable_batches=0;
    else if(d->wide_stable_batches<6U) {
        if(d->wide_trim_active && fabs(d->phase_error_rad)<0.5)
            ++d->wide_stable_batches;
        else d->wide_stable_batches=0;
    }
    return true;
}
