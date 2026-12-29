/* Same ADC samples for all three checks. Each profile is one synthetic board.
 * A 40 kHz calibration enters only the wanted hypothesis, never the synthesis.
 * The two reject hypotheses always use the nominal 620 ns scan spacing. */
#include "scan_phase.h"
#ifdef TEST_WEAK_GUARD
#include "weak_bearing_guard.h"
#endif
#include <stdio.h>
#include <math.h>
#ifdef TEST_STREAM_STAGGER
#include "stagger_150k.h"
#endif
#ifdef TEST_MISSION_REPLAY
#include "phase_mission.h"
#endif

extern BeaconObservation phase_baseline, phase_nominal;
extern ScanPhase phase_measured;
BeaconObservation stream150(const uint16_t *samples, const BeaconCalibration *cal);
static const double tau = 6.283185307179586;
static uint16_t raw[600*8];

typedef struct {
    unsigned seen, aligned, wrong, streak, longest, triple_wrong;
} Counts;

static void update(Counts *count, BeaconObservation obs, bool lit, double angle)
{
    const bool aligned = lit && obs.detected && fabs(remainder(obs.bearing_rad-angle,tau)) <= tau/16;
    count->seen += obs.detected;
    count->aligned += aligned;
    count->wrong += obs.detected && !aligned;
    count->streak = obs.detected && !aligned ? count->streak+1 : 0;
    if (count->streak > count->longest) count->longest = count->streak;
    if (count->streak == 3) ++count->triple_wrong;
}

int main(void)
{
    BeaconCalibration cal = {0};
    for (unsigned c=0;c<8;++c) cal.channels[c] = (BeaconChannel){(float)(tau*c/8),1};
#ifdef TEST_MISSION_REPLAY
    puts("board,step_ns,offset_hz,lamp,image_hz,image,separation_deg,mode,track,windows,seen,aligned,wrong,triple_wrong,longest_wrong,trials,any_enabled,any_correct,any_wrong,any_wrong_forward,ticks,enabled,bad_ticks,bad_forward,bad_turn,worst_run");
#else
    puts("board,step_ns,offset_hz,lamp,image_hz,image,separation_deg,mode,windows,seen,aligned,wrong,triple_wrong,longest_wrong");
#endif
    unsigned board, step;
    int read;
    while ((read=scanf("%u%u",&board,&step)) == 2) {
        /* Re/im of relative transimpedance at each carrier frequency. */
        double gain[3][8], phase[3][8];
        for (unsigned f=0;f<3;++f) {
            for (unsigned c=0;c<8;++c) {
                double x,y;
                if (scanf("%lf%lf",&x,&y) != 2) return 2;
                gain[f][c]=hypot(x,y);
                phase[f][c]=atan2(y,x);
            }
        }
        for (unsigned c=0;c<8;++c) {
            double correction;
            if (scanf("%lf",&correction) != 1) return 3;
            for (unsigned k=0;k<3;++k) {
                const double angle = k == 0 ? correction : tau*(k==1 ? -110000 : 190000)*c*620e-9;
                phase_measured.co[k][c]=(float)cos(angle);
                phase_measured.si[k][c]=(float)sin(angle);
            }
        }
#ifdef TEST_PHASE_HOLDOUT
        static const int cases[][3] = {{3,0,0},{12,0,0},{0,5,0},{0,30,0},{3,12,-45},{3,30,60},
                                       {5,15,120},{12,6,-30},{5,5,-90},{8,20,20}};
        static const int offsets[] = {-425,-125,83,275,475};
#else
        static const int cases[][3] = {{2,0,0},{7,0,0},{0,3,0},{0,16,0},{7,3,90},{7,7,45},
                                       {7,7,90},{7,16,90},{7,7,180},{7,7,0}};
        static const int offsets[] = {-200,0,200};
#endif
        for (unsigned scenario=0;scenario<sizeof cases/sizeof cases[0];++scenario) {
            const int lamp=cases[scenario][0], image=cases[scenario][1], gap=cases[scenario][2];
            for (unsigned f=1;f<=(image ? 2u : 1u);++f) {
                const int hz = image ? (f==1 ? 110000 : 190000) : 0;
                for (unsigned d=0;d<sizeof offsets/sizeof offsets[0];++d) {
                    const int detune=image ? offsets[d] : 0;
                    Counts stats[3] = {{0}};
#ifdef TEST_MISSION_REPLAY
                    DriveTotals totals[3][TRACKS]={0};
                    BeaconObservation series[3][TRIAL_WINDOWS];
#endif
#ifdef TEST_PHASE_TIMER_PPM
                    const double clock_ratio=1+TEST_PHASE_TIMER_PPM*1e-6;
#endif
                    for (unsigned k=0;k<16;++k) {
#ifdef TEST_PHASE_HOLDOUT
                        const double angle=tau*(k+.68)/16;
                        const double carrier=k%2 ? 40173 : 39769;
                        uint32_t random=0x6723b12u+7919u*k+board;
#else
                        const double carrier=40000;
                        const double angle=tau*(k+.19)/16;
                        uint32_t random=0x7ba23271u+3129u*k;
#endif
                        for (unsigned m=0;m<3;++m) stats[m].streak=0;
#ifdef TEST_WEAK_GUARD
                        WeakHistory hist[3]={0};
#endif
                        for (unsigned win=0;win<6;++win) {
                            for (unsigned c=0;c<8;++c) {
                                const double dx=angle-tau*c/8;
                                const double a=lamp*fmax(0,cos(dx))*gain[0][c];
                                const double b=image*fmax(0,cos(dx+gap*tau/360))*gain[f][c];
                                for (unsigned i=0;i<600;++i) {
#ifdef TEST_PHASE_TIMER_PPM
                                    /* Only scale the 12 MHz timer. The channel spacing
                                     * is set by the distinct ADC clock, held nominal. */
                                    double t=((i+600*win)/150000.0+scan_shift(i)/12000000.0)/
                                             clock_ratio+c*step*1e-9;
#else
                                    double t=(i+600*win)/150000.0+c*step*1e-9;
#ifdef TEST_STREAM_STAGGER
                                    t+=scan_shift(i)/12000000.0;
#endif
#endif
#ifdef TEST_PHASE_HOLDOUT
                                    /* Common timing perturbation up to 1/2 of one 12 MHz tick
                                     * and a separate 1/48 MHz gap before the final channel. */
                                    t+=sin(tau*(i+600*win+5*k)/37)/24000000.0+(c==7 ? 1/48000000.0 : 0);
#endif
                                    const double v=a*cos(tau*carrier*t+.41*k+phase[0][c])+
                                        b*cos(tau*(hz+detune)*t+.76*k+.3+phase[f][c]);
                                    random=1664525u*random+1013904223u;
                                    const double noise=((random>>16)/32768.0-1)*8;
                                    raw[8*i+c]=(uint16_t)lround(2048+v+noise+13*sin(tau*10000*t));
                                }
                            }
                            BeaconObservation corrected=stream150(raw,&cal);
#ifdef TEST_WEAK_GUARD
                            /* Independent candidate tracks on precisely the same original observations. */
                            const BeaconObservation input=phase_baseline;
                            phase_baseline=weak_guard(&hist[0],input,12);
                            phase_nominal=weak_guard(&hist[1],input,18);
                            corrected=weak_guard(&hist[2],input,24);
#endif
                            update(&stats[0],phase_baseline,lamp>0,angle);
                            update(&stats[1],phase_nominal,lamp>0,angle);
                            update(&stats[2],corrected,lamp>0,angle);
#ifdef TEST_MISSION_REPLAY
                            series[0][win]=phase_baseline;
                            series[1][win]=phase_nominal;
                            series[2][win]=corrected;
#endif
                        }
#ifdef TEST_MISSION_REPLAY
                        for (unsigned m=0;m<3;++m) drive_trial(totals[m],series[m],angle,lamp>0);
#endif
                    }
#if defined(TEST_SWEEP_RESPONSE)
                    const char *names[]={"fixed","restored","restored18"};
#elif defined(TEST_WEAK_GUARD)
                    const char *names[]={"guard12","guard18","guard24"};
#else
                    const char *names[]={"original","nominal","calibrated"};
#endif
                    for (unsigned m=0;m<3;++m) {
                        const Counts *s=&stats[m];
#ifdef TEST_MISSION_REPLAY
                        const char *labels[]={"cold","warm","cold_gap","warm_gap"};
                        for (unsigned t=0;t<TRACKS;++t) {
                            const DriveTotals *r=&totals[m][t];
                            assert(r->trials==80 && r->ticks==400);
                            printf("%u,%u,%d,%d,%d,%d,%d,%s,%s,96,%u,%u,%u,%u,%u,"
                                   "%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
                                   board,step,detune,lamp,hz,image,gap,names[m],labels[t],s->seen,s->aligned,
                                   s->wrong,s->triple_wrong,s->longest,r->trials,r->any_enabled,r->any_correct,
                                   r->any_wrong,r->any_wrong_forward,r->ticks,r->enabled,r->wrong,r->wrong_forward,
                                   r->wrong_turn,r->worst_run);
                        }
#else
                        printf("%u,%u,%d,%d,%d,%d,%d,%s,96,%u,%u,%u,%u,%u\n",
                               board,step,detune,lamp,hz,image,gap,names[m],s->seen,s->aligned,
                               s->wrong,s->triple_wrong,s->longest);
#endif
                    }
                    if (!image) break;
                }
            }
        }
    }
    return read==EOF ? 0 : 1;
}
