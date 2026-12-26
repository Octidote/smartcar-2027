/* Synthetic 150 kS/s stress windows, independent of course geometry.
 * Deliberately keep phase continuous across windows in a run. */
#include "beacon.h"
#include <math.h>
#include <stdio.h>
#include "stagger_150k.h"

BeaconObservation stream150(const uint16_t *samples, const BeaconCalibration *cal);

static const double tau = 6.2831853071795864769;
static uint32_t state;
static uint16_t samples[600*8];
#ifdef TEST_CUTOFF_SWEEP
static unsigned cutoff;
#endif

enum Test { DARK, PWM, ONE, OPPOSITE, REAL, IMAGE };
static void trial(enum Test kind, int noise, int offset, int level, const BeaconCalibration *cal)
{
    static const char *labels[] = {"dark","pwm","single","opposite","lamp","image"};
    unsigned detected = 0, good = 0, longest = 0, locks = 0, windows = 0;
    for (unsigned k = 0; k < 32; ++k) {
        const double angle = tau*(k+.23)/32;
        const double duty = (1 + k%15)/16.0;
        const double rate = kind == IMAGE ? 110000 : 40000;
        const double phase = .39*k;
        state = 0xd251c781u + k*305127u;
        unsigned streak = 0;
        for (unsigned win = 0; win < 12; ++win) {
            for (unsigned c = 0; c < 8; ++c) {
                const double dx = cos(angle - tau*c/8);
                const double gain = kind == ONE ? (double)(c==k%8) :
                                    kind == OPPOSITE ? fabs(dx) : fmax(0,dx);
                for (unsigned i = 0; i < 600; ++i) {
                    double t = (i+600*win)/150000.0 + c*0.62e-6;
#ifdef TEST_STREAM_STAGGER
                    t += scan_shift(i)/12000000.0;
#endif
                    const double tr = (10000 + (kind == PWM ? offset : 0))*t + phase/tau;
                    const double source = kind == DARK ? 0 : kind == PWM ?
                        ((tr-floor(tr)) < duty ? 1 : -1) : cos(tau*(rate+offset)*t + phase);
                    const double bg = kind == PWM ? 0 : 13*sin(tau*tr);
                    state = state*22695477u + 1u;
                    const double random = ((state>>16)/32768.0-1)*noise;
                    double signal = level*gain*source;
#ifdef TEST_CUTOFF_SWEEP
                    if (i >= cutoff) signal = 0;
#endif
                    samples[i*8+c] = (uint16_t)lround(2048 + signal + bg + random);
                }
            }
            const BeaconObservation obs = stream150(samples,cal);
            ++windows;
            detected += obs.detected;
            good += obs.detected && kind == REAL && fabs(remainder(obs.bearing_rad-angle,tau)) <= tau/16;
            streak = obs.detected ? streak + 1 : 0;
            locks += streak == 3;
            if (streak > longest) longest = streak;
        }
    }
#ifdef TEST_CUTOFF_SWEEP
    printf("%u,", cutoff);
#endif
    printf("%s,%d,%d,%d,%u,%u,%u,%u,%u\n",labels[kind],noise,offset,level,windows,detected,good,locks,longest);
}

int main(void)
{
    BeaconCalibration cal = {0};
    for (unsigned c = 0; c < 8; ++c) cal.channels[c] = (BeaconChannel){(float)(tau*c/8),1};
#ifdef TEST_CUTOFF_SWEEP
    printf("lit_scans,");
#endif
    puts("case,noise,offset_hz,peak,windows,detected,aligned,three_in_row,longest");
#ifdef TEST_IMAGE_SWEEP
    /* offset_hz relative to 110 kHz. Include a genuine in-band interferer
     * and higher-order aliases, where the timing trick may fail. */
    const int centers[] = {40000,110000,190000,260000,340000,410000,490000,560000,640000};
    const int amplitudes[] = {3,7,40};
    for (unsigned i = 0; i < sizeof centers / sizeof centers[0]; ++i)
        for (int detune = -200; detune <= 200; detune += 200)
            for (unsigned j = 0; j < 3; ++j)
                trial(IMAGE,8,centers[i]-110000+detune,amplitudes[j],&cal);
#elif defined(TEST_CUTOFF_SWEEP)
    const unsigned stops[] = {300, 450, 525, 575, 600};
    const int levels[] = {2,3,5,20};
    for (unsigned k = 0; k < 5; ++k) {
        cutoff = stops[k];
        for (int offset = -200; offset <= 200; offset += 200)
            for (unsigned j = 0; j < 4; ++j) trial(REAL,8,offset,levels[j],&cal);
    }
#else
    const int levels[] = {2,3,5,7,10,16,40};
    for (int n=4; n<=12; n+=4) {
        trial(DARK,n,0,0,&cal);
        for (unsigned l=0; l<7; ++l) {
            for (int offset=-50; offset<=50; offset+=50)
                trial(PWM,n,offset,levels[l],&cal);
            if (l<4) {
                trial(ONE,n,0,levels[l],&cal);
                trial(OPPOSITE,n,0,levels[l],&cal);
                for (int offset=-200; offset<=200; offset+=200)
                    trial(REAL,n,offset,levels[l],&cal);
                trial(IMAGE,n,0,levels[l],&cal);
            }
        }
    }
#endif
    return 0;
}
