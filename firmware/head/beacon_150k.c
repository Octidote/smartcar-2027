/* Independent UART experiment. Fixed unit gains, 150 kS/s per channel. */
#include "beacon.h"
#include <math.h>
#include <string.h>

_Static_assert(BEACON_DMA_SCANS == 30 && BEACON_BLOCK_SAMPLES == 150 &&
               BEACON_BLOCKS == 4 && BEACON_CHANNELS == 8, "unexpected sampling layout");
static const BeaconCalibration *prepared;
static float axes[8][2];

void beacon_prepare_axes(const BeaconCalibration *cal)
{
    prepared = NULL;
    if (!cal) return;
    for (unsigned c = 0; c < 8; ++c) {
        if (cal->channels[c].gain_correction != 1 ||
            !isfinite(cal->channels[c].azimuth_rad)) return;
        axes[c][0] = cosf(cal->channels[c].azimuth_rad);
        axes[c][1] = sinf(cal->channels[c].azimuth_rad);
    }
    prepared = cal;
}

/* Ten 15-sample periods folded per ms. Q10 coefficients with exact DC
 * cancellation. Worst partial sum <= 150 * 4095 * 1026 < INT32_MAX.
 * Convert to Q5 peak ADC counts (150/2 * 1024 / 32 = 2400). */
static int32_t q5(int32_t x) { return (x + (x < 0 ? -1200 : 1200)) / 2400; }
static int64_t sq(int32_t x) { return (int64_t)x * x; }

static void finish_block(BeaconAcquisition *a)
{
    static const int16_t c4[] = {1026,-107,-1002,316,935,-512,-828,685};
    static const int16_t s4[] = {0,1018,-213,-974,416,887,-602,-761};
    static const int16_t c2[] = {1026,685,-107,-828,-1002,-512,316,935};
    static const int16_t s2[] = {0,761,1018,602,-213,-887,-974,-416};
    static const int16_t c3[] = {1024,316,-828,-828,316,1024,316,-828};
    static const int16_t s3[] = {0,974,602,-602,-974,0,974,602};
    static const int16_t c5[] = {1024,-512,-512,1024,-512,-512,1024,-512};
    static const int16_t s5[] = {0,887,-887,0,887,-887,0,887};
    const unsigned block = a->scans / 150u - 1u;
    int64_t carrier = 0, harmonic = 0, adjacent = 0;
    for (unsigned ch = 0; ch < 8; ++ch) {
        const int32_t *b = a->bins[ch];
        int32_t i = c4[0]*b[0], q = 0, u = c2[0]*b[0], v = 0;
        int32_t m = c3[0]*b[0], n = 0, r = c5[0]*b[0], s = 0;
        for (unsigned j = 1; j <= 7; ++j) {
            const int32_t sum = b[j] + b[15-j], diff = b[j] - b[15-j];
            i += c4[j]*sum;
            q += s4[j]*diff;
            u += c2[j]*sum;
            v += s2[j]*diff;
            m += c3[j]*sum;
            n += s3[j]*diff;
            r += c5[j]*sum;
            s += s5[j]*diff;
        }
        int32_t *iq = a->iq[ch][block];
        iq[0] = q5(i);
        iq[1] = q5(q);
        carrier += sq(iq[0]) + sq(iq[1]);
        harmonic += sq(q5(u)) + sq(q5(v));
        adjacent += sq(q5(m)) + sq(q5(n)) + sq(q5(r)) + sq(q5(s));
#ifdef TEST_STREAM_COHERENT
        /* A 10 kHz pulse train creates a family of phase-stable harmonics.
         * Keep signed projections until the full window is available. */
        const int32_t h[] = {q5(u), q5(v), q5(m), q5(n), q5(r), q5(s)};
        for (unsigned k = 0; k < 6; ++k) {
            if (!block) a->harmonics[ch][k] = 0;
            a->harmonics[ch][k] += h[k];
        }
#endif
    }
    /* A pulsed 10 kHz trigger can also contain 40 kHz. Check its second
     * harmonic across channels; this can suppress a simultaneous real lamp. */
    if ((harmonic > sq(108) && 4*harmonic > carrier) || adjacent > 16*carrier)
        a->trigger = true;
    memset(a->bins, 0, sizeof a->bins);
}

#ifdef TEST_STREAM_REASONS
/* Host-only labels. Keep the UART image and its frame format unchanged. */
const char *stream150_reason;
#define REASON(name) (stream150_reason = (name))
#else
#define REASON(name) ((void)0)
#endif
#define VETO(condition, name) do { if (condition) { REASON(name); return out; } } while (0)
#ifdef TEST_STREAM_COHERENT
/* A single drift estimate is shared by all channels. Do not sum IQ
 * between photodiodes: their analog and scan phase offsets differ. */
static BeaconObservation weak_window(const BeaconAcquisition *a, float dot, float cross, float pairs)
{
    BeaconObservation out = {0};
    VETO(pairs <= 0 || dot < -.12f*pairs, "frequency");
    const float mag = sqrtf(dot*dot + cross*cross);
    VETO(mag < .36f*pairs, "coherence");
    const float co = dot/mag, si = cross/mag;
    float x = 0, y = 0, sum = 0, peak = 0, early = 0, late = 0;
    int64_t unwanted = 0, peak_h2 = 0;
    unsigned mask = 0;
    for (unsigned c = 0; c < 8; ++c) {
        for (unsigned k = 0; k < 6; ++k) unwanted += sq(a->harmonics[c][k]);
        float i = 0, q = 0, first_i = 0, first_q = 0;
        for (unsigned j = 0; j < 4; ++j) {
            const float next_i = i*co - q*si + (float)a->iq[c][j][0];
            q = q*co + i*si + (float)a->iq[c][j][1];
            i = next_i;
            if (j == 1) {
                first_i = i;
                first_q = q;
                i = q = 0;
            }
        }
        early += first_i*first_i + first_q*first_q;
        late += i*i + q*q;
        i += first_i*(co*co-si*si) - first_q*(2*co*si);
        q += first_q*(co*co-si*si) + first_i*(2*co*si);
        const float e = i*i + q*q;
        if (e > peak) {
            peak = e;
            peak_h2 = sq(a->harmonics[c][0])+sq(a->harmonics[c][1]);
        }
        if (e >= 128*128) mask |= 1u << c;
        const float w = e > 4096 ? e-4096 : 0;
        sum += w;
        x += w*axes[c][0];
        y += w*axes[c][1];
    }
    VETO(peak < 200*200, "peak");
    VETO((float)peak_h2 > .25f*peak, "harmonics");
    VETO((float)unwanted > 6*128*128 + .5f*sum, "harmonics");
    VETO(!(mask & ((mask << 1) | (mask >> 7))), "neighbor");
    VETO(early < .4f*late || late < .4f*early, "dropout");
    VETO(x*x+y*y < .64f*sum*sum, "direction");
    REASON("coherent");
    out.directionality = fminf(1, sqrtf(x*x+y*y)/sum);
    out.peak_counts = sqrtf(peak)/128;
    out.bearing_rad = atan2f(y,x);
    out.detected = true;
    return out;
}
#endif
static BeaconObservation decide(const BeaconAcquisition *a)
{
    BeaconObservation out = {0};
#ifdef TEST_STREAM_REASONS
    VETO(a->clipped, "rail");
    VETO(a->trigger, "interference");
#else
    if (a->clipped || a->trigger) return out;
#endif
#ifdef TEST_STREAM_COHERENT
    int64_t dominant_h2 = 0;
#endif
    int64_t dot = 0, cross = 0, total = 0, peak = 0, blocks[4] = {0};
    float x = 0, y = 0, weight = 0;
    float early_x = 0, early_y = 0, late_x = 0, late_y = 0;
    unsigned mask = 0;
    for (unsigned c = 0; c < 8; ++c) {
        int64_t energy = 0;
        int64_t early = 0;
        for (unsigned j = 0; j < 4; ++j) {
            const int32_t *p = a->iq[c][j];
            const int64_t e = sq(p[0]) + sq(p[1]);
            blocks[j] += e;
            energy += e;
            if (j == 1) early = energy;
            if (j) {
                const int32_t *r = a->iq[c][j-1];
                dot += (int64_t)p[0]*r[0] + (int64_t)p[1]*r[1];
                cross += (int64_t)p[1]*r[0] - (int64_t)p[0]*r[1];
            }
        }
        if (energy >= 4*sq(48)) mask |= 1u << c;
        if (energy > peak) {
            peak = energy;
#ifdef TEST_STREAM_COHERENT
            dominant_h2 = sq(a->harmonics[c][0])+sq(a->harmonics[c][1]);
#endif
        }
        total += energy;
        /* Subtract 0.5 count^2/block of isotropic bench noise only from
         * the direction estimate. Coherence still uses every sample. */
        const float w = energy > 2048 ? (float)(energy-2048) : 0;
        x += axes[c][0]*w;
        y += axes[c][1]*w;
        weight += w;
        early_x += axes[c][0]*(float)early;
        early_y += axes[c][1]*(float)early;
        late_x += axes[c][0]*(float)(energy-early);
        late_y += axes[c][1]*(float)(energy-early);
    }
#ifndef TEST_STREAM_COHERENT
#ifdef TEST_STREAM_REASONS
    VETO(peak < 4*sq(73), "peak");
    VETO(!(mask & ((mask << 1) | (mask >> 7))), "neighbor");
#else
    if (peak < 4*sq(73) || !(mask & ((mask << 1) | (mask >> 7)))) return out;
#endif
#endif
    for (unsigned j = 0; j < 4; ++j)
        VETO(blocks[j]*8 < total, "dropout");
    /* Withhold a stale midpoint when the light changes within a window.
     * tan(33.75 degrees) is about 0.668. */
    VETO(fabsf(early_x*late_y-early_y*late_x) >= .668f*(early_x*late_x+early_y*late_y), "turn");
    const float d = (float)dot, s = (float)cross, t = (float)total;
    const float pairs = t - .5f*(float)(blocks[0]+blocks[3]);
#ifdef TEST_STREAM_COHERENT
    /* The coherent four-block sum has four times the power scale
     * of the sum of individual block powers for a stationary tone. */
    VETO(dominant_h2 > peak, "pwm");
    if (peak < 4*sq(73) || !(mask & ((mask << 1) | (mask >> 7))) ||
        d*d+s*s < .4225f*pairs*pairs || x*x+y*y < .49f*weight*weight) {
        VETO(peak >= 4*sq(128), "strong");
        return weak_window(a, d, s, pairs);
    }
#endif
#ifdef TEST_STREAM_REASONS
    VETO(d < -.25f*pairs, "frequency");
    VETO(d*d+s*s < .4225f*pairs*pairs, "coherence");
    VETO(x*x+y*y < .49f*weight*weight, "direction");
    REASON("valid");
#else
    if (d < -.25f*pairs || d*d+s*s < .4225f*pairs*pairs || x*x+y*y < .49f*weight*weight) return out;
#endif
    out.directionality = sqrtf(x*x+y*y)/weight;
    out.peak_counts = sqrtf((float)peak)/64;
    out.bearing_rad = atan2f(y,x);
    out.detected = true;
    return out;
}

BeaconCaptureStatus beacon_acquire(BeaconAcquisition *a, const uint32_t words[BEACON_DMA_WORDS],
                                  uint32_t chunk, bool loss, const BeaconCalibration *cal,
                                  BeaconObservation *out, BeaconDiagnostics *diag)
{
    *out = (BeaconObservation){0};
    if (!prepared || cal != prepared || diag || loss ||
        (a->have_chunk && a->next_chunk != chunk)) goto discard;
#if defined(HEAD_BENCH_COHERENT) && !defined(HEAD_BENCH_REFERENCE_FOLD)
    /* Each half-buffer contains two complete 15-scan periods. Combine
     * equal phases once, keeping both tags and both rail checks. */
    _Static_assert(BEACON_DMA_SCANS == 30, "Two periods per DMA interrupt");
    uint32_t invalid = 0, rail = 0;
    for (unsigned c = 0; c < 8; ++c) {
        const uint32_t tag = c == 7 ? 0x82000000u : 0x81000000u | (c << 20);
        for (unsigned j = 0; j < 15; ++j) {
            const uint32_t a0 = words[j*8+c], a1 = words[(j+15)*8+c];
            invalid |= (a0 ^ tag) | (a1 ^ tag);
            const uint32_t v0 = (a0 >> 3) & 4095u, v1 = (a1 >> 3) & 4095u;
            /* Both 0 and 4095 become >=4094 after unsigned subtraction. */
            rail |= (uint32_t)(v0-1u >= 4094u) | (uint32_t)(v1-1u >= 4094u);
            a->bins[c][j] += (int32_t)(v0 + v1);
        }
    }
    if (invalid & 0x87f38000u) goto discard;
    if (rail) a->clipped = true;
#else
    for (unsigned j = 0; j < BEACON_DMA_SCANS; ++j) {
        for (unsigned c = 0; c < 8; ++c) {
            const uint32_t word = words[j*8+c];
            const uint32_t tag = c == 7 ? 0x82000000u : 0x81000000u | (c << 20);
            if ((word & 0x87f38000u) != tag) goto discard;
            const int32_t value = (int32_t)((word >> 3) & 4095u);
            if (!value || value == 4095) a->clipped = true;
            a->bins[c][j % 15] += value;
        }
    }
#endif
    a->next_chunk = chunk + 1u;
    a->have_chunk = true;
    a->scans += BEACON_DMA_SCANS;
    if (a->scans % 150u == 0) finish_block(a);
    if (a->scans < BEACON_SAMPLES) return BEACON_ACQUIRING;
    *out = decide(a);
    a->scans = 0;
    a->clipped = a->trigger = false;
    return BEACON_WINDOW_READY;
discard:
    memset(a, 0, sizeof *a);
    return BEACON_WINDOW_DISCARDED;
}
