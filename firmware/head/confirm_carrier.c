/* Second-rate veto on a stopped SWD capture. Never creates a bearing. */
#include "beacon.h"
#include <math.h>

enum { SEGMENT = 135, PERIOD = 15 };
_Static_assert(BEACON_CHANNELS == 8, "Expected D1 to D8");

/* At 150 kS/s each 15 samples span four carrier periods and one trigger
 * period. The 160 kS/s images at 120 and 200 kHz instead land at 30/50. */
typedef struct { float x, y; } Tone;

static Tone project(const float bins[PERIOD], unsigned harmonic)
{
    float x = 0, y = 0;
    for (unsigned j = 0; j < PERIOD; ++j) {
        const float angle = 6.28318530718f * (float)(j * harmonic) / PERIOD;
        x += bins[j] * cosf(angle);
        y += bins[j] * sinf(angle);
    }
    return (Tone){x * (2.0f / SEGMENT), y * (2.0f / SEGMENT)};
}

static float peak_of(Tone tone)
{
    return hypotf(tone.x, tone.y);
}

BeaconObservation confirm_carrier(const uint16_t *data, const BeaconCalibration *settings,
                                  BeaconObservation first, const char **reason)
{
    const BeaconObservation none = {0};
    *reason = "first_not_detected";
    if (!first.detected || !isfinite(first.bearing_rad) || !isfinite(first.peak_counts) ||
        first.peak_counts <= 0) return none;
    *reason = "second_clipped";
    for (unsigned i = 0; i < 288u * BEACON_CHANNELS; ++i) {
        if (data[i] == 0 || data[i] >= BEACON_ADC_MAX) return none;
    }
    float combined_x = 0, combined_y = 0, combined_power = 0;
    Tone previous[BEACON_CHANNELS];
    float dot = 0, cross = 0, energy = 0;
    for (unsigned block = 0; block < 2; ++block) {
        float x = 0, y = 0, total = 0, peak = 0, image = 0;
        for (unsigned ch = 0; ch < BEACON_CHANNELS; ++ch) {
            float bins[PERIOD] = {0};
            /* Discard 18 scans after restarting the ADC trigger. */
            const unsigned start = 18u + block * SEGMENT;
            for (unsigned i = 0; i < SEGMENT; ++i) {
                bins[i % PERIOD] += (float)data[(start + i)*BEACON_CHANNELS + ch] - 2048.0f;
            }
            const Tone carrier = project(bins, 4);
            const float amplitude = peak_of(carrier);
            image = fmaxf(image, fmaxf(peak_of(project(bins, 3)), peak_of(project(bins, 5))));
            /* Compare the complex spatial patterns up to a common phase
             * rotation. A disappearing lamp leaves only noise in the tail. */
            energy += amplitude * amplitude;
            if (!block) previous[ch] = carrier;
            else {
                dot += previous[ch].x*carrier.x + previous[ch].y*carrier.y;
                cross += previous[ch].x*carrier.y - previous[ch].y*carrier.x;
            }
            if (amplitude < 1.5f) continue;
            const float weight = amplitude * amplitude;
            x += weight * cosf(settings->channels[ch].azimuth_rad);
            y += weight * sinf(settings->channels[ch].azimuth_rad);
            total += weight;
            peak = fmaxf(peak, amplitude);
        }
        const float norm = hypotf(x, y);
        /* Both segments must support the same sector. Compare the finer
         * direction after summing energy, independent of carrier phase. */
        *reason = "second_image_energy";
        if (image > fmaxf(2.5f, .5f*peak)) return none;
        *reason = "second_amplitude";
        if (peak < 1.75f || peak < .5f*first.peak_counts || peak > 2.0f*first.peak_counts) return none;
        *reason = "second_direction";
        if (norm < .5f*total || x*cosf(first.bearing_rad) + y*sinf(first.bearing_rad) < .79335334f*norm)
            return none;
        combined_x += x;
        combined_y += y;
        combined_power += total;
    }
    const float length = hypotf(combined_x, combined_y);
    *reason = "second_unstable";
    if (2*hypotf(dot,cross) < .60f*energy) return none;
    *reason = "combined_direction";
    if (length < .6f*combined_power ||
        combined_x*cosf(first.bearing_rad) + combined_y*sinf(first.bearing_rad) < .92387953f*length) return none;
    *reason = "consistent";
    return first;
}
