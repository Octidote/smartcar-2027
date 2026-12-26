#include "beacon.h"
#include <stdlib.h>
#include <math.h>
#ifdef TEST_SCAN_PHASE
#include "scan_phase.h"
static ScanPhase filter;
static bool prepared;
#ifdef TEST_PHASE_COMPARE
/* Compare decisions on precisely the same acquisition. */
BeaconObservation phase_baseline, phase_nominal;
ScanPhase phase_measured;
#endif
static void prepare_filter(void)
{
    const double freq[] = {40000, -110000, 190000};
    for (unsigned k = 0; k < 3; ++k) {
        for (unsigned c = 0; c < 8; ++c) {
            const double rotation = 6.283185307179586 * freq[k] * c * 620e-9;
            filter.co[k][c] = (float)cos(rotation);
            filter.si[k][c] = (float)sin(rotation);
        }
    }
    prepared = true;
}
#endif
#ifdef TEST_SWEEP_CLOCK
BeaconObservation timed_window(const uint16_t *data, BeaconAcquisition *a);
#elif defined(TEST_STREAM_STAGGER)
#include "stagger_150k.h"
/* Correct the mean delay of each completed block before the final decision.
 * The last block is on the nominal grid. Never used on uniform captures. */
static void rotate_blocks(BeaconAcquisition *a)
{
    static float co[3], si[3];
    if (!co[0]) {
        for (unsigned b = 0; b < 3; ++b) {
            unsigned sum = 0;
            for (unsigned i = 0; i < 150; ++i) sum += scan_shift(150*b+i);
            const double angle = 6.283185307179586 * sum / (150*300);
            co[b] = (float)cos(angle);
            si[b] = (float)sin(angle);
        }
    }
    for (unsigned b = 0; b < 3; ++b)
        for (unsigned c = 0; c < 8; ++c) {
            int32_t *p = a->iq[c][b];
            const float i = (float)p[0], q = (float)p[1];
            p[0] = (int32_t)lroundf(co[b]*i - si[b]*q);
            p[1] = (int32_t)lroundf(si[b]*i + co[b]*q);
        }
}
#endif

#ifdef TEST_STREAM_TAIL
/* Estimate the phase step from the first three blocks only. Test whether
 * the last block still supports that extrapolation on the same channels. */
static bool tail_present(const BeaconAcquisition *a)
{
    float dot = 0, cross = 0;
    for (unsigned c = 0; c < 8; ++c) {
        for (unsigned b = 1; b <= 2; ++b) {
            const int32_t *p = a->iq[c][b], *r = a->iq[c][b-1];
            dot += (float)p[0]*(float)r[0] + (float)p[1]*(float)r[1];
            cross += (float)p[1]*(float)r[0] - (float)p[0]*(float)r[1];
        }
    }
    const float mag = sqrtf(dot*dot+cross*cross);
    if (!(mag > 0)) return false;
    const float co = dot/mag, si = cross/mag;
    float projection = 0, energy = 0;
    for (unsigned c = 0; c < 8; ++c) {
        float i = 0, q = 0;
        for (unsigned b = 0; b < 3; ++b) {
            const float x = i + (float)a->iq[c][b][0], y = q + (float)a->iq[c][b][1];
            i = x*co - y*si;
            q = x*si + y*co;
        }
        energy += i*i + q*q;
        projection += i*(float)a->iq[c][3][0] + q*(float)a->iq[c][3][1];
    }
    return 3*projection > 0.25f*energy;
}
#endif

BeaconObservation stream150(const uint16_t *samples, const BeaconCalibration *cal)
{
    static BeaconAcquisition state;
    BeaconObservation out;
    beacon_prepare_axes(cal);
#ifdef TEST_SWEEP_CLOCK
    out = timed_window(samples, &state);
#else
    static uint32_t seq = UINT32_MAX - 12u;
    for (unsigned j = 0; j < 20; ++j) {
        uint32_t words[BEACON_DMA_WORDS];
        for (unsigned i = 0; i < BEACON_DMA_WORDS; ++i) {
            const unsigned c = i%8;
            words[i] = (c == 7 ? 0x82000000u : 0x81000000u | (c << 20)) | ((uint32_t)*samples++ << 3);
        }
#ifdef TEST_STREAM_STAGGER
        if (j == 19) rotate_blocks(&state);
#endif
        if (beacon_acquire(&state, words, seq++, false, cal, &out, NULL) !=
            (j == 19 ? BEACON_WINDOW_READY : BEACON_ACQUIRING) || (j != 19 && out.detected)) abort();
    }
#endif
#ifdef TEST_STREAM_TAIL
    if (out.detected && !tail_present(&state)) return (BeaconObservation){0};
#endif
#ifdef TEST_SCAN_PHASE
    if (!prepared) prepare_filter();
#ifdef TEST_PHASE_COMPARE
    phase_baseline = phase_nominal = out;
    if (out.detected && !phase_accept(&state, &filter)) phase_nominal = (BeaconObservation){0};
    if (out.detected && !phase_accept(&state, &phase_measured)) return (BeaconObservation){0};
#else
    if (out.detected && !phase_accept(&state, &filter)) return (BeaconObservation){0};
#endif
#endif
    return out;
}
