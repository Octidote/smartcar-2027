/* Host-only experiment on sequential ADC conversions, not simultaneous ADCs.
 * For x=cos(2 pi f t + phi), this receiver's I + jQ has phase -phi for a
 * positive-frequency tone. At 150 kS/s the three explanations of the same
 * samples advance across channels as +110, -40 and -190 kHz. Compare each
 * against the predicted phase change of a 40 kHz source. No divisions by
 * a small amplitude, no phase unwrap across the D8/D1 boundary.
 */
#ifndef TEST_SCAN_PHASE_H
#define TEST_SCAN_PHASE_H

#include "beacon.h"

typedef struct {
    float co[3][8], si[3][8];
} ScanPhase;

static inline bool phase_accept(const BeaconAcquisition *a, const ScanPhase *p)
{
    float score[3] = {0};
    int64_t energy[8] = {0}, peak = 0;
    for (unsigned c = 0; c < 8; ++c) {
        for (unsigned b = 0; b < 4; ++b) {
            const int32_t *v = a->iq[c][b];
            energy[c] += (int64_t)v[0]*v[0]+(int64_t)v[1]*v[1];
        }
        if (energy[c] > peak) peak = energy[c];
    }
    if (peak == 0) return false;
    float weight[8];
    for (unsigned c = 0; c < 8; ++c) {
        weight[c] = (float)energy[c] / (float)peak;
    }
    for (unsigned b = 0; b < BEACON_BLOCKS; ++b) {
        for (unsigned mode = 0; mode < 3; ++mode) {
            float x = 0, y = 0;
            for (unsigned c = 0; c < BEACON_CHANNELS; ++c) {
                const float i = (float)a->iq[c][b][0], q = (float)a->iq[c][b][1];
                const float co = p->co[mode][c], si = p->si[mode][c];
                x += weight[c]*(co*i - si*q);
                y += weight[c]*(si*i + co*q);
            }
            score[mode] += x*x + y*y;
        }
    }
#ifdef TEST_PHASE_MARGIN
    /* A tentative advantage of an alias hypothesis is insufficient to
     * veto a bearing. Threshold is a host experiment, not a radio setting. */
    return score[0]*1.03f >= score[1] && score[0]*1.03f >= score[2];
#else
    return score[0] > score[1] && score[0] > score[2];
#endif
}

#endif
