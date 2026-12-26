/* Host only. Use the existing integer scaling and final vetoes. This
 * translation unit replaces beacon_150k.c in the clock experiment alone. */
#include "../firmware/head/beacon_150k.c"
#include "stagger_150k.h"

static int16_t basis[150][8];
static bool basis_ready;
#ifdef TEST_SWEEP_FIT_PPM
/* Host-only estimate from a separately measured sine reference. No use of
 * the synthesizer's TEST_PHASE_TIMER_PPM, a channel angle, or a lamp label. */
static const double timer_scale=1+TEST_SWEEP_FIT_PPM*1e-6;
static int32_t rotate_q16[4][4][2];

static int32_t rotated(int32_t a,int32_t b,int32_t c,int32_t d)
{
    const int64_t v=(int64_t)a*b+(int64_t)c*d;
    return (int32_t)((v+(v<0 ? -32768 : 32768))/65536);
}
#endif

/* Q10 sinusoidal weights with zero DC. Remove the response to the measured
 * 10 kHz fundamental and both image bands (center and +/-200 Hz) before
 * quantizing the 20/30/40/50 kHz projections. */
static void prepare_basis(void)
{
    if (basis_ready) return;
    enum { N = 15 };
    static double nuisance[N][150];
    double z[150], theta[150];
    for (unsigned j=0; j<150; ++j) {
        theta[j] = 6.283185307179586*(80*j+scan_shift(j))/1200;
#ifdef TEST_SWEEP_FIT_PPM
        theta[j] /= timer_scale;
#endif
        nuisance[0][j] = 1;
        const double tones[] = {1,11,19,10.98,11.02,18.98,19.02};
        for (unsigned t=0; t<(N-1)/2; ++t) {
            nuisance[1+t*2][j]=cos(tones[t]*theta[j]);
            nuisance[2+t*2][j]=sin(tones[t]*theta[j]);
        }
    }
    const unsigned order[] = {4,2,3,5};
    for (unsigned k=1; k<N+8; ++k) {
        for (unsigned j=0; j<150; ++j) {
            if (k<N) z[j] = nuisance[k][j];
            else {
                const double angle = order[(k-N)/2]*theta[j];
                z[j] = k%2 ? cos(angle) : sin(angle);
            }
        }
        for (unsigned t=0; t<N && t<k; ++t) {
            double num=0, den=0;
            for (unsigned j=0; j<150; ++j) {
                num += nuisance[t][j]*z[j];
                den += nuisance[t][j]*nuisance[t][j];
            }
            for (unsigned j=0; j<150; ++j) z[j] -= nuisance[t][j]*num/den;
        }
        if (k<N) memcpy(nuisance[k],z,sizeof z);
        else {
            int total=0;
            for (unsigned j=0; j<150; ++j) {
                const int v = (int)lround(1024*z[j]);
                basis[j][k-N] = (int16_t)v;
                total += v;
            }
            basis[0][k-N] = (int16_t)(basis[0][k-N]-total);
        }
    }
#ifdef TEST_SWEEP_FIT_PPM
    for (unsigned b=0; b<4; ++b) {
        for (unsigned p=0; p<4; ++p) {
            const double angle=6.283185307179586*10*b*order[p]*(1/timer_scale-1);
            rotate_q16[b][p][0]=(int32_t)lround(65536*cos(angle));
            rotate_q16[b][p][1]=(int32_t)lround(65536*sin(angle));
        }
    }
#endif
    basis_ready = true;
}

BeaconObservation timed_window(const uint16_t *data, BeaconAcquisition *a)
{
    prepare_basis();
    *a = (BeaconAcquisition){0};
    for (unsigned b=0; b<4; ++b) {
        int64_t carrier=0, harmonic=0, adjacent=0;
        for (unsigned c=0; c<8; ++c) {
            int32_t accum[8]={0};
            for (unsigned j=0; j<150; ++j) {
                const uint16_t v=data[(150*b+j)*8+c];
                if (!v || v>=4095) {
                    a->clipped=true;
                    return decide(a);
                }
                const int32_t sample=(int32_t)v-2048;
                for (unsigned k=0;k<8;++k) accum[k]+=sample*basis[j][k];
            }
#ifdef TEST_SWEEP_FIT_PPM
            /* Rephase each block to the beginning of the 4 ms capture.
             * Positive-sine IQ rotates in the opposite direction to a tone. */
            for (unsigned p=0;p<4;++p) {
                const int32_t x=accum[2*p], y=accum[2*p+1];
                const int32_t co=rotate_q16[b][p][0], si=rotate_q16[b][p][1];
                accum[2*p]=rotated(x,co,y,-si);
                accum[2*p+1]=rotated(y,co,x,si);
            }
#endif
            for (unsigned k=0;k<8;++k) {
                const int32_t v=q5(accum[k]);
                if (k<2) {
                    a->iq[c][b][k]=v;
                    carrier+=sq(v);
                } else {
                    a->harmonics[c][k-2]+=v;
                    if (k<4) harmonic+=sq(v);
                    else adjacent+=sq(v);
                }
            }
        }
        if ((harmonic>sq(108) && 4*harmonic>carrier) || adjacent>16*carrier) a->trigger=true;
    }
    return decide(a);
}
