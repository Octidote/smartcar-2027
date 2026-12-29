/* Host-only sensitivity study. Never used in a firmware build. Feed the same
 * eight ADC channels into the unchanged C decoder with each 40 kHz basis.
 * The two other outputs are used by scan_phase_mix.c as parallel trials. */
#ifndef TEST_SWEEP_FIT_PPM
#error "Provide a measured-clock hypothesis"
#endif
#include "sweep_clock.c"
#include "scan_phase.h"
#include "weak_bearing_guard.h"
#include <assert.h>
#include <stdlib.h>

BeaconObservation phase_baseline, phase_nominal;
ScanPhase phase_measured;
static int16_t original[150][2], normalized[150][2];
static double average_gain, recovery;
static bool ready;

static void prepare_response(void)
{
    prepare_basis();
    /* Evaluate the actual quantized response to cos and sin, without using
     * the synthetic lamp, its direction, the ADC noise or the true clock. */
    double fit[2][2]={0};
    for (unsigned j=0;j<150;++j) {
        const double t=6.283185307179586*4*(80*j+scan_shift(j))/1200/timer_scale;
        for (unsigned row=0;row<2;++row) {
            original[j][row]=basis[j][row];
            fit[row][0]+=basis[j][row]*cos(t)/(75*1024);
            fit[row][1]+=basis[j][row]*sin(t)/(75*1024);
        }
    }
    average_gain=(fit[0][0]+fit[1][1])/2;
    /* Keep the nominal transfer, cap the extra gain at 1.8. Avoid a
     * near-singular inverse. The existing decoder thresholds are unchanged. */
    recovery=fmin(1.8,fmax(1.,.947/average_gain));
    assert(average_gain>.2 && average_gain<1.1);
    for (unsigned row=0;row<2;++row) {
        int sum=0;
        for (unsigned j=0;j<150;++j) {
            const int n=(int)lround(original[j][row]*recovery);
            assert(abs(n)<8192);
            normalized[j][row]=(int16_t)n;
            sum+=n;
        }
        const int corrected=(int)normalized[0][row]-sum;
        assert(abs(corrected)<8192);
        normalized[0][row]=(int16_t)corrected;
        int64_t bound=0;
        for (unsigned j=0;j<150;++j) bound+=abs(normalized[j][row]);
        assert((bound*4095+1200)<INT32_MAX);
    }
    ready=true;
}

static void select_weight(int16_t weights[150][2])
{
    for (unsigned j=0;j<150;++j) {
        basis[j][0]=weights[j][0];
        basis[j][1]=weights[j][1];
    }
}

BeaconObservation stream150(const uint16_t *samples, const BeaconCalibration *cal)
{
    static unsigned windows;
    static WeakHistory history;
    if (!ready) prepare_response();
    if (windows++%6==0) history=(WeakHistory){0};
    BeaconAcquisition state;
    beacon_prepare_axes(cal);
    select_weight(original);
    phase_baseline=timed_window(samples,&state);
    select_weight(normalized);
    phase_nominal=timed_window(samples,&state);
    return weak_guard(&history,phase_nominal,18);
}

#ifdef TEST_RESPONSE_REPORT
#include <stdio.h>
int main(int argc, char **argv)
{
    if (argc!=2) return 1;
    prepare_response();
    printf("%.9f,%.9f\n",average_gain,recovery);
    FILE *f=fopen(argv[1],"rb");
    if (!f) return 2;
    BeaconCalibration cal={0};
    for (unsigned c=0;c<8;++c)
        cal.channels[c]=(BeaconChannel){(float)(6.283185307179586*c/8),1};
    beacon_prepare_axes(&cal);
    uint16_t samples[4800];
    size_t n;
    while ((n=fread(samples,sizeof(uint16_t),4800,f))==4800) {
        BeaconAcquisition state;
        for (unsigned i=0;i<2;++i) {
            select_weight(i ? normalized : original);
            BeaconObservation out=timed_window(samples,&state);
            printf("%s,%u,%.9g,%.9g,%u%c",stream150_reason,(unsigned)out.detected,
                   (double)out.bearing_rad,(double)out.peak_counts,(unsigned)state.trigger,i ? '\n' : ',');
        }
    }
    int bad=n!=0 || ferror(f);
    return fclose(f)==0 && !bad ? 0 : 3;
}
#endif
