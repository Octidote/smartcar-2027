/* Second pass on a completed optical capture. Never run in the DMA ISR. */
#include "beacon.h"

#include <math.h>

_Static_assert(BEACON_SAMPLE_HZ == 160000 && BEACON_BLOCK_SAMPLES == 160 &&
               BEACON_CHANNELS == 8 && BEACON_BLOCKS == 4, "Check bin and geometry assumptions");

typedef struct {
#ifdef TEST_PHASE_POOL
    float x[4], y[4];
#else
    float amplitude, drift;
#endif
} WeakTone;

static bool weak_tone(const uint16_t *input, unsigned stride, WeakTone *tone)
{
    static const float c[8] = {1, .9238795f, .7071068f, .3826834f, 0, -.3826834f, -.7071068f, -.9238795f};
#ifndef TEST_PHASE_POOL
    float last_x = 0, last_y = 0, low = 4, high = -4, peak = 0, sum = 0;
    bool stable = true;
#endif
    for (unsigned b = 0; b < BEACON_BLOCKS; ++b) {
        int bins[16] = {0}, total = 0;
        uint64_t squared = 0;
        for (unsigned i = 0; i < BEACON_BLOCK_SAMPLES; ++i) {
            const int v = input[(b * BEACON_BLOCK_SAMPLES + i) * stride];
            if (v == 0 || v >= BEACON_ADC_MAX) return false;
            bins[i % 16] += v;
            total += v;
            squared += (unsigned)(v * v);
        }
        /* Fold ten trigger periods. After subtracting the fundamental
         * and the carrier, coherent harmonics of a PWM trigger remain. */
        float x = 0, y = 0, tx = 0, ty = 0, power = 0;
        for (unsigned i = 0; i < 16; ++i) {
            const float v = ((float)bins[i] - (float)total / 16.0f) * 0.1f;
            power += v * v;
            if (i % 4 == 0) x += v;
            if (i % 4 == 1) y += v;
            if (i % 4 == 2) x -= v;
            if (i % 4 == 3) y -= v;
            if (i < 8) {
                const float delta = (float)(bins[i] - bins[i + 8]) * 0.1f;
                tx += delta * c[i];
                ty += delta * c[i > 4 ? i - 4 : 4 - i];
            }
        }
        const float amplitude = hypotf(x, y) / 8.0f;
        const float rest = power / 16.0f - (x*x + y*y + tx*tx + ty*ty) / 128.0f;
        /* Reject large non-periodic noise even when it cancels during folding. */
        const float variance = (float)(squared * 160u - (uint64_t)total * (unsigned)total) / 25600.0f;
        if (rest > 7.0f || variance - power / 16.0f > 40.0f || amplitude >= 12.0f) return false;
#ifdef TEST_PHASE_POOL
        tone->x[b] = x / 8.0f;
        tone->y[b] = y / 8.0f;
#else
        peak = fmaxf(peak, amplitude);
        sum += amplitude;
        if (amplitude < 2.0f) stable = false;
        if (b != 0) {
            const float drift = atan2f(last_x*y - last_y*x, last_x*x + last_y*y);
            low = fminf(low, drift);
            high = fmaxf(high, drift);
        }
        last_x = x;
        last_y = y;
#endif
    }
#ifndef TEST_PHASE_POOL
    if (stable && peak < 0.4f * sum && high - low < 0.95f && low > -2.1f && high < 2.1f) {
        tone->amplitude = sum / 4.0f;
        tone->drift = (low + high) / 2.0f;
    }
#endif
    return true;
}

#ifdef TEST_PHASE_POOL
/* Unrelated ADC scan delays change the absolute phase of each channel.
 * A single emitter still gives the same rotation from one block to the next.
 * Add complex lag products, never the raw I/Q of different channels. */
static BeaconObservation pooled_bearing(const WeakTone tones[8], const BeaconCalibration *settings,
                                         BeaconObservation primary)
{
    float dot = 0, cross = 0, norm = 0;
    for (unsigned i = 0; i < 8; ++i) {
        const WeakTone *t = &tones[i];
        for (unsigned b = 1; b < 4; ++b) {
            const float re = t->x[b-1]*t->x[b] + t->y[b-1]*t->y[b];
            const float im = t->x[b-1]*t->y[b] - t->y[b-1]*t->x[b];
            dot += re;
            cross += im;
            norm += hypotf(re, im);
        }
    }
    const float mag = hypotf(dot, cross);
    if (mag <= 0 || mag < .75f*norm || dot < -.40f*mag) return primary;
    const float c = dot / mag, s = cross / mag;
    float ax = 0, ay = 0, total = 0, peak = 0;
    unsigned mask = 0, strongest = 0;
    for (unsigned i = 0; i < 8; ++i) {
        const WeakTone *t = &tones[i];
        float x = 0, y = 0, power = 0;
        for (unsigned b = 0; b < 4; ++b) {
            const float next = x*c - y*s + t->x[b];
            y = y*c + x*s + t->y[b];
            x = next;
            power += t->x[b]*t->x[b] + t->y[b]*t->y[b];
        }
        const float a = hypotf(x, y) * .25f;
        /* A new lamp can illuminate different channels for just one block.
         * Check every channel, even ones absent from the averaged bearing. */
        float px = x * .25f, py = y * .25f;
        for (unsigned b = 4; b-- > 0;) {
            const float dx = px - t->x[b], dy = py - t->y[b];
            if (dx*dx + dy*dy > 2.5f*2.5f) return primary;
            const float next = px*c + py*s;
            py = py*c - px*s;
            px = next;
        }
        if (a < 1.5f || 4*a*a < .80f*power) continue;
        mask |= 1u << i;
        if (a > peak) {
            strongest = i;
            peak = a;
        }
        const float weight = a*a;
        ax += weight * cosf(settings->channels[i].azimuth_rad);
        ay += weight * sinf(settings->channels[i].azimuth_rad);
        total += weight;
    }
    const unsigned neighbours = (1u << ((strongest + 1u) % 8u)) | (1u << ((strongest + 7u) % 8u));
    if (peak < 2.5f || !(mask & neighbours) || hypotf(ax,ay) < .70f*total) return primary;
    return (BeaconObservation){.bearing_rad = atan2f(ay,ax), .peak_counts = peak,
        .directionality = fminf(1.0f, hypotf(ax,ay) / total), .detected = true};
}
#endif

static BeaconObservation recover(const uint16_t *channels[BEACON_CHANNELS], unsigned stride,
                                 const BeaconCalibration *settings, BeaconObservation primary)
{
    if (primary.detected || primary.peak_counts > 0 || !settings->check_carrier_phase ||
        settings->min_amplitude_counts != 12.0f || settings->min_directionality != .55f ||
        settings->min_tone_fraction != .54f || settings->check_bearing_consistency) return primary;
    WeakTone tones[BEACON_CHANNELS] = {0};
    for (unsigned i = 0; i < BEACON_CHANNELS; ++i) {
        const BeaconChannel *axis = &settings->channels[i];
        if (axis->gain_correction != 1.0f || !isfinite(axis->azimuth_rad) ||
            !weak_tone(channels[i], stride, &tones[i])) return primary;
    }
#ifdef TEST_PHASE_POOL
    return pooled_bearing(tones, settings, primary);
#else
    float x = 0, y = 0, total = 0, peak = 0;
    for (unsigned i = 0; i < BEACON_CHANNELS; ++i) {
        const BeaconChannel *axis = &settings->channels[i];
        const float amplitude = tones[i].amplitude;
        x += amplitude * cosf(axis->azimuth_rad);
        y += amplitude * sinf(axis->azimuth_rad);
        total += amplitude;
        peak = fmaxf(peak, amplitude);
    }
    if (peak < 3.5f || hypotf(x,y) < .70f * total) return primary;
    for (unsigned i = 0; i < BEACON_CHANNELS; ++i) {
        const WeakTone a = tones[i], b = tones[(i + 1) % BEACON_CHANNELS];
        if (fmaxf(a.amplitude,b.amplitude) == peak && fminf(a.amplitude,b.amplitude) >= 3.0f &&
            fabsf(a.drift - b.drift) <= .40f) {
            return (BeaconObservation){.bearing_rad = atan2f(y,x), .peak_counts = peak,
                .directionality = fminf(1.0f, hypotf(x,y)/total), .detected = true};
        }
    }
    return primary;
#endif
}

BeaconObservation weak_carrier(const uint16_t input[BEACON_CHANNELS][BEACON_SAMPLES],
                               const BeaconCalibration *settings, BeaconObservation primary)
{
    const uint16_t *channels[BEACON_CHANNELS];
    for (unsigned i = 0; i < BEACON_CHANNELS; ++i) channels[i] = input[i];
    return recover(channels, 1, settings, primary);
}

#ifdef TEST_PHASE_POOL
BeaconObservation pool_scans(const uint16_t *input, const BeaconCalibration *settings, BeaconObservation primary)
{
    const uint16_t *channels[BEACON_CHANNELS];
    for (unsigned i = 0; i < BEACON_CHANNELS; ++i) channels[i] = input + i;
    return recover(channels, BEACON_CHANNELS, settings, primary);
}
#endif
