#include "beacon.h"
#ifdef HEAD_BENCH_PROFILE
#include "snapshot_profile.h"
#endif

#include <math.h>

_Static_assert(BEACON_BLOCK_SAMPLES % BEACON_DMA_SCANS == 0, "DMA chunks must divide the tone block");
_Static_assert(BEACON_DMA_SCANS % 4 == 0, "A DMA chunk must contain whole carrier cycles");
_Static_assert(BEACON_BLOCKS == 4, "The persistence check requires three of four blocks");
#if defined(HEAD_BENCH_ALIAS_DIAGNOSTIC)
_Static_assert(BEACON_BLOCK_SAMPLES % 5 == 0, "Alias diagnostic needs whole five-sample periods per block");
#endif

/* MCXA153 RESFIFO fields, with 12-bit single-ended conversion data in D[14:3]. */
#define ADC_FIFO_VALID (UINT32_C(1) << 31)
#define ADC_FIFO_COMMAND_SHIFT 24u
#define ADC_FIFO_LOOP_SHIFT 20u
#define ADC_FIFO_TAGS (ADC_FIFO_VALID | UINT32_C(0x07f38000))

#if defined(HEAD_BENCH_REJECT_10K)
_Static_assert(BEACON_SAMPLE_HZ == 160000 && BEACON_BLOCK_SAMPLES == 160,
               "10 kHz projection needs ten complete 16-sample cycles");

/* Estimate only the trigger fundamental. Opposite bins cancel DC exactly.
 * Ten 12-bit samples per bin, eight differences per axis, Q10 weights. */
static float trigger_energy(BeaconChannelAccumulator *accumulator)
{
    static const int32_t cosine[8] = {1024, 946, 724, 392, 0, -392, -724, -946};
    static const int32_t sine[8] = {0, 392, 724, 946, 1024, 946, 724, 392};
    int32_t x = 0, y = 0;
    for (unsigned i = 0; i < 8; ++i) {
        const int32_t delta = accumulator->trigger_phase[i] - accumulator->trigger_phase[i + 8];
        x += delta * cosine[i];
        y += delta * sine[i];
        accumulator->trigger_phase[i] = accumulator->trigger_phase[i + 8] = 0;
    }
    const float scale = 1.0f / (1024.0f * BEACON_BLOCK_SAMPLES);
    const float re = (float)x * scale, im = (float)y * scale;
    return 2.0f * (re * re + im * im);
}
#endif

#if !defined(HEAD_BENCH_ALIAS_DIAGNOSTIC)
static inline void accumulate_cycle(BeaconChannelAccumulator *accumulator,
                                    uint32_t a, uint32_t b, uint32_t c, uint32_t d)
{
#if defined(HEAD_BENCH_REJECT_10K)
    const unsigned bin = accumulator->trigger_index;
    accumulator->trigger_phase[bin] += (int32_t)a;
    accumulator->trigger_phase[bin + 1] += (int32_t)b;
    accumulator->trigger_phase[bin + 2] += (int32_t)c;
    accumulator->trigger_phase[bin + 3] += (int32_t)d;
    accumulator->trigger_index = (bin + 4u) & 15u;
#endif
    accumulator->rail_hits += (unsigned)(a == 0 || a >= BEACON_ADC_MAX)
                             + (unsigned)(b == 0 || b >= BEACON_ADC_MAX)
                             + (unsigned)(c == 0 || c >= BEACON_ADC_MAX)
                             + (unsigned)(d == 0 || d >= BEACON_ADC_MAX);
    accumulator->i_sum += (int32_t)a - (int32_t)c;
    accumulator->q_sum += (int32_t)b - (int32_t)d;
    accumulator->sample_sum += a + b + c + d;
    /* A single uint16_t square fits in uint32_t, while the block needs uint64_t. */
    accumulator->squared_sum += (uint64_t)(a * a) + b * b + c * c + d * d;
}
#endif

#if defined(HEAD_BENCH_ALIAS_DIAGNOSTIC)
static inline void accumulate_alias_cycle(BeaconChannelAccumulator *accumulator, const uint16_t samples[4], uint32_t e)
{
    const uint32_t a = samples[0], b = samples[1], c = samples[2], d = samples[3];
    accumulator->rail_hits += (unsigned)(a == 0 || a >= BEACON_ADC_MAX) +
                              (unsigned)(b == 0 || b >= BEACON_ADC_MAX) + (unsigned)(c == 0 || c >= BEACON_ADC_MAX) +
                              (unsigned)(d == 0 || d >= BEACON_ADC_MAX) + (unsigned)(e == 0 || e >= BEACON_ADC_MAX);
    /* Q10 weights for bin 2 of a five-point DFT, with an exact zero DC sum. */
    accumulator->i_sum += 1024 * (int32_t)a - 828 * (int32_t)(b + e) + 316 * (int32_t)(c + d);
    accumulator->q_sum += 602 * ((int32_t)b - (int32_t)e) + 974 * ((int32_t)d - (int32_t)c);
    accumulator->sample_sum += a + b + c + d + e;
    accumulator->squared_sum += (uint64_t)(a * a) + b * b + c * c + d * d + e * e;
}
#endif

static void finish_block(BeaconChannelAccumulator *accumulator, const BeaconCalibration *calibration, unsigned block)
{
    const float block_size = (float)BEACON_BLOCK_SAMPLES;
#if defined(HEAD_BENCH_ALIAS_DIAGNOSTIC)
    const float i_mean = (float)accumulator->i_sum / (1024.0f * block_size);
    const float q_mean = (float)accumulator->q_sum / (1024.0f * block_size);
#else
    const float i_mean = (float)accumulator->i_sum / block_size;
    const float q_mean = (float)accumulator->q_sum / block_size;
#endif
    const float carrier_energy = 2.0f * (i_mean * i_mean + q_mean * q_mean);
    accumulator->carrier_energy += carrier_energy;
    accumulator->window_sum += accumulator->sample_sum;
    const uint64_t variance = accumulator->squared_sum * BEACON_BLOCK_SAMPLES
                            - (uint64_t)accumulator->sample_sum * accumulator->sample_sum;
    const float signal_energy = (float)variance / (block_size * block_size);
    accumulator->signal_energy += signal_energy;
    /* Keep raw diagnostic energy comparable between images. Bound the
     * discount so a large interferer cannot hide its own harmonics. */
    float decision_energy = signal_energy;
#if defined(HEAD_BENCH_REJECT_10K)
    decision_energy -= fminf(0.75f * signal_energy, trigger_energy(accumulator));
#endif
    accumulator->block_tones[block] = decision_energy > 0.0f && carrier_energy >= calibration->min_tone_fraction * decision_energy
                                    ? carrier_energy : 0.0f;
    if (calibration->check_carrier_phase) {
        accumulator->block_i[block] = i_mean;
        accumulator->block_q[block] = q_mean;
    }
    accumulator->i_sum = 0;
    accumulator->q_sum = 0;
    accumulator->sample_sum = 0;
    accumulator->squared_sum = 0;
}

static bool carrier_phase_supported(const BeaconChannelAccumulator *channel)
{
    /* Adjacent 1 ms blocks from a 350 Hz offset rotate by 126 degrees.
     * For a negative dot product, square both sides to avoid a square root.
     * A single disturbed block should not veto a surviving adjacent pair. */
    const float cosine_squared = 0.3454915f;
    for (unsigned block = 1; block < BEACON_BLOCKS; ++block) {
        const float left = channel->block_tones[block - 1u], right = channel->block_tones[block];
        if (left <= 0.0f || right <= 0.0f) {
            continue;
        }
        const float dot = channel->block_i[block - 1u] * channel->block_i[block] +
                          channel->block_q[block - 1u] * channel->block_q[block];
        /* The stored carrier energies are twice the squared vector norms. */
        if (dot >= 0.0f || dot * dot <= 0.25f * cosine_squared * left * right) {
            return true;
        }
    }
    return false;
}

static bool bearing_supported(const BeaconChannelAccumulator channels[BEACON_CHANNELS],
                              const BeaconCalibration *calibration, unsigned contributing,
                              float x, float y)
{
    /* Compare each block against the persistent result. Include channels
     * absent from the persistent result: a brief conflicting direction
     * should count as evidence against that block. */
    const float cosine_squared = 0.8535534f; /* cos(22.5 degrees) squared */
    const float norm_squared = x * x + y * y;
    float block_x[BEACON_BLOCKS] = {0}, block_y[BEACON_BLOCKS] = {0};
    float totals[BEACON_BLOCKS] = {0};
    unsigned supported = 0;
    for (unsigned ch = 0; ch < BEACON_CHANNELS; ++ch) {
        const BeaconChannel *axis = &calibration->channels[ch];
        if (!isfinite(axis->azimuth_rad) || !isfinite(axis->gain_correction) || axis->gain_correction <= 0.0f ||
            channels[ch].rail_hits > BEACON_SAMPLES / 100) {
            continue;
        }
        if (calibration->check_carrier_phase && (contributing & (1u << ch)) == 0u &&
            !carrier_phase_supported(&channels[ch])) {
            continue;
        }
        const float cosine = cosf(axis->azimuth_rad), sine = sinf(axis->azimuth_rad);
        for (unsigned block = 0; block < BEACON_BLOCKS; ++block) {
            const float strength = sqrtf(2.0f * channels[ch].block_tones[block]) * axis->gain_correction;
            if (!(strength >= calibration->min_amplitude_counts) || !isfinite(strength)) {
                continue;
            }
            block_x[block] += strength * cosine;
            block_y[block] += strength * sine;
            totals[block] += strength;
        }
    }
    for (unsigned block = 0; block < BEACON_BLOCKS; ++block) {
        const float dot = x * block_x[block] + y * block_y[block];
        const float mag_squared = block_x[block] * block_x[block] + block_y[block] * block_y[block];
        const float required = calibration->min_directionality * totals[block];
        if (dot > 0.0f && dot * dot >= cosine_squared * norm_squared * mag_squared &&
            mag_squared >= required * required) {
            ++supported;
        }
    }
    return supported >= 3u;
}

#ifdef HEAD_BENCH_QUEUED
static float axis_x[BEACON_CHANNELS], axis_y[BEACON_CHANNELS];
static const BeaconCalibration *prepared;

void beacon_prepare_axes(const BeaconCalibration *settings)
{
    for (unsigned i = 0; i < BEACON_CHANNELS; ++i) {
        axis_x[i] = cosf(settings->channels[i].azimuth_rad);
        axis_y[i] = sinf(settings->channels[i].azimuth_rad);
    }
    prepared = settings;
}

/* All stored energies are finite nonnegative binary32, including +0 for
 * rejected blocks. Their unsigned bit patterns preserve the sort order. */
static float persistent_energy(const float tone[4])
{
    _Static_assert(sizeof(float) == sizeof(uint32_t), "Expected binary32");
    uint32_t a[4];
    __builtin_memcpy(a, tone, sizeof a);
    uint32_t lo = a[0] < a[1] ? a[0] : a[1], hi = a[0] < a[1] ? a[1] : a[0];
    for (unsigned i = 2; i < 4; ++i) {
        if (a[i] < hi) {
            hi = a[i] < lo ? lo : a[i];
            if (a[i] < lo) lo = a[i];
        }
    }
    float result;
    __builtin_memcpy(&result, &hi, sizeof result);
    return result;
}
#endif

static BeaconObservation finish_window(const BeaconChannelAccumulator channels[BEACON_CHANNELS],
                                       const BeaconCalibration *calibration)
{
    BeaconObservation result = {0};
    float x = 0.0f;
    float y = 0.0f;
    float total = 0.0f;
    unsigned clipped = 0, contributing = 0;

    if (!isfinite(calibration->min_amplitude_counts) || calibration->min_amplitude_counts <= 0.0f ||
        !(calibration->min_tone_fraction > 0.0f && calibration->min_tone_fraction <= 1.0f) ||
        !(calibration->min_directionality > 0.0f && calibration->min_directionality <= 1.0f)) {
        return result;
    }
    for (unsigned channel = 0; channel < BEACON_CHANNELS; ++channel) {
        const BeaconChannelAccumulator *accumulator = &channels[channel];
        const BeaconChannel *axis = &calibration->channels[channel];
        const bool saturated = accumulator->rail_hits > BEACON_SAMPLES / 100;
        if (saturated) {
            clipped |= 1u << channel;
        }
        const float *tone = accumulator->block_tones;
        /* The second-lowest energy is supported by at least three blocks.
         * A brief burst cannot dominate a channel's weight in the bearing. */
#ifdef HEAD_BENCH_QUEUED
        const float second_lowest = persistent_energy(tone);
#else
        const float low_first = fminf(tone[0], tone[1]);
        const float low_last = fminf(tone[2], tone[3]);
        const float second_lowest = fminf(fmaxf(low_first, low_last),
            fminf(fmaxf(tone[0], tone[1]), fmaxf(tone[2], tone[3])));
#endif
        if (second_lowest <= 0.0f) {
            continue;
        }
        const float strength = sqrtf(2.0f * second_lowest) * axis->gain_correction;
        if (!isfinite(axis->azimuth_rad) || !isfinite(strength) || strength < calibration->min_amplitude_counts) {
            continue;
        }
        if (calibration->check_carrier_phase && !carrier_phase_supported(accumulator)) {
            /* The clipped bit still protects bearings in this blind sector. */
            continue;
        }
        if (saturated) {
            /* Removing a clipped carrier can leave a strong but biased vector. */
            return (BeaconObservation){0};
        }
#ifdef HEAD_BENCH_QUEUED
        if (calibration == prepared) {
            x += strength * axis_x[channel];
            y += strength * axis_y[channel];
        } else
#endif
        {
            x += strength * cosf(axis->azimuth_rad);
            y += strength * sinf(axis->azimuth_rad);
        }
        total += strength;
        contributing |= 1u << channel;
        result.peak_counts = fmaxf(result.peak_counts, strength);
    }

    if (total > 0.0f) {
        result.directionality = fminf(1.0f, hypotf(x, y) / total);
        result.detected = result.directionality >= calibration->min_directionality;
        if (result.detected) {
            /* A clipped channel without a measurable tone still leaves a blind
             * sector when its axis faces the candidate direction. */
            for (unsigned channel = 0; clipped != 0 && channel < BEACON_CHANNELS; ++channel) {
                if ((clipped & (1u << channel)) != 0u) {
                    const float azimuth = calibration->channels[channel].azimuth_rad;
                    if (!isfinite(azimuth) || cosf(azimuth) * x + sinf(azimuth) * y > 0.0f) {
                        result.directionality = 0.0f;
                        result.detected = false;
                        return result;
                    }
                }
            }
            if (calibration->check_bearing_consistency && !bearing_supported(channels, calibration, contributing, x, y)) {
                result.detected = false;
                result.directionality = 0.0f;
            } else {
                result.bearing_rad = atan2f(y, x);
            }
        }
    }
    return result;
}

BeaconObservation beacon_observe(const uint16_t samples[BEACON_CHANNELS][BEACON_SAMPLES],
                                 const BeaconCalibration *calibration)
{
    BeaconChannelAccumulator channels[BEACON_CHANNELS] = {0};
    for (unsigned channel = 0; channel < BEACON_CHANNELS; ++channel) {
        const uint16_t *input = samples[channel];
        for (unsigned block = 0; block < BEACON_SAMPLES; block += BEACON_BLOCK_SAMPLES) {
#if defined(HEAD_BENCH_ALIAS_DIAGNOSTIC)
            for (unsigned i = block; i < block + BEACON_BLOCK_SAMPLES; i += 5) {
                accumulate_alias_cycle(&channels[channel], &input[i], input[i + 4u]);
            }
#else
            for (unsigned i = block; i < block + BEACON_BLOCK_SAMPLES; i += 4) {
                accumulate_cycle(&channels[channel], input[i], input[i + 1], input[i + 2], input[i + 3]);
            }
#endif
            finish_block(&channels[channel], calibration, block / BEACON_BLOCK_SAMPLES);
        }
    }
    return finish_window(channels, calibration);
}

#ifdef HEAD_BENCH_PROFILE
/* Reuse the production block and window reductions without transposing
 * the 10 KiB first segment or allocating another ADC frame. */
BeaconObservation observe_scans(const uint16_t *adc, const BeaconCalibration *settings)
{
    BeaconChannelAccumulator channels[BEACON_CHANNELS] = {0};
    for (unsigned ch = 0; ch < BEACON_CHANNELS; ++ch) {
        for (unsigned b = 0; b < BEACON_BLOCKS; ++b) {
            for (unsigned i = 0; i < BEACON_BLOCK_SAMPLES; i += 4) {
                const uint16_t *p = adc + (b * BEACON_BLOCK_SAMPLES + i) * BEACON_CHANNELS + ch;
                accumulate_cycle(&channels[ch], p[0], p[BEACON_CHANNELS],
                                 p[2 * BEACON_CHANNELS], p[3 * BEACON_CHANNELS]);
            }
            finish_block(&channels[ch], settings, b);
        }
    }
    return finish_window(channels, settings);
}
#endif

static uint32_t expected_adc_tag(unsigned channel)
{
    if (channel == BEACON_CHANNELS - 1) {
        return ADC_FIFO_VALID | (BEACON_ADC_LAST_COMMAND << ADC_FIFO_COMMAND_SHIFT);
    }
    return ADC_FIFO_VALID | (BEACON_ADC_FIRST_COMMAND << ADC_FIFO_COMMAND_SHIFT) | (channel << ADC_FIFO_LOOP_SHIFT);
}

BeaconCaptureStatus beacon_acquire(BeaconAcquisition *acquisition,
                                  const uint32_t words[BEACON_DMA_WORDS], uint32_t chunk,
                                  bool hardware_loss, const BeaconCalibration *calibration,
                                  BeaconObservation *observation, BeaconDiagnostics *diagnostics)
{
    *observation = (BeaconObservation){0};
    if (hardware_loss || (acquisition->have_chunk && chunk != acquisition->next_chunk)) {
        *acquisition = (BeaconAcquisition){0};
        return BEACON_WINDOW_DISCARDED;
    }

#if defined(HEAD_BENCH_ALIAS_DIAGNOSTIC)
    for (unsigned scan = 0; scan < BEACON_DMA_SCANS; ++scan) {
        const unsigned phase = (acquisition->scans + scan) % 5u;
        for (unsigned ch = 0; ch < BEACON_CHANNELS; ++ch) {
            const uint32_t sample = words[scan * BEACON_CHANNELS + ch];
            if ((sample & ADC_FIFO_TAGS) != expected_adc_tag(ch)) {
                *acquisition = (BeaconAcquisition){0};
                return BEACON_WINDOW_DISCARDED;
            }
            BeaconChannelAccumulator *channel = &acquisition->channels[ch];
            const uint16_t counts = (uint16_t)((sample >> 3) & BEACON_ADC_MAX);
            if (phase < 4u) {
                channel->partial_cycle[phase] = counts;
            } else {
                accumulate_alias_cycle(channel, channel->partial_cycle, counts);
            }
        }
    }
#else
    for (unsigned i = 0; i < BEACON_DMA_WORDS; i += 4 * BEACON_CHANNELS) {
        for (unsigned channel = 0; channel < BEACON_CHANNELS; ++channel) {
            const uint32_t expected = expected_adc_tag(channel);
            const unsigned index = i + channel;
            const uint32_t a = words[index];
            const uint32_t b = words[index + BEACON_CHANNELS];
            const uint32_t c = words[index + 2 * BEACON_CHANNELS];
            const uint32_t d = words[index + 3 * BEACON_CHANNELS];
            if ((a & ADC_FIFO_TAGS) != expected || (b & ADC_FIFO_TAGS) != expected ||
                (c & ADC_FIFO_TAGS) != expected || (d & ADC_FIFO_TAGS) != expected) {
                *acquisition = (BeaconAcquisition){0};
                return BEACON_WINDOW_DISCARDED;
            }
            accumulate_cycle(&acquisition->channels[channel], (a >> 3) & BEACON_ADC_MAX, (b >> 3) & BEACON_ADC_MAX,
                             (c >> 3) & BEACON_ADC_MAX, (d >> 3) & BEACON_ADC_MAX);
        }
    }
#endif
    acquisition->next_chunk = chunk + 1u;
    acquisition->have_chunk = true;
    acquisition->scans += BEACON_DMA_SCANS;
    if (acquisition->scans % BEACON_BLOCK_SAMPLES == 0) {
        const unsigned block = acquisition->scans / BEACON_BLOCK_SAMPLES - 1u;
        for (unsigned channel = 0; channel < BEACON_CHANNELS; ++channel) {
            finish_block(&acquisition->channels[channel], calibration, block);
        }
    }
    if (acquisition->scans < BEACON_SAMPLES) {
        return BEACON_ACQUIRING;
    }

    *observation = finish_window(acquisition->channels, calibration);
    if (diagnostics) {
        for (unsigned channel = 0; channel < BEACON_CHANNELS; ++channel) {
            const BeaconChannelAccumulator *accumulator = &acquisition->channels[channel];
            const float peak = sqrtf(2.0f * accumulator->carrier_energy / (float)BEACON_BLOCKS);
            const float tone_fraction = accumulator->signal_energy > 0.0f
                ? fminf(1.0f, accumulator->carrier_energy / accumulator->signal_energy) : 0.0f;
            diagnostics->channels[channel] = (BeaconChannelReading){
                .mean_counts = (uint16_t)((accumulator->window_sum + BEACON_SAMPLES / 2u) / BEACON_SAMPLES),
                .carrier_peak_counts = (uint16_t)(peak + 0.5f),
                .tone_permille = (uint16_t)(tone_fraction * 1000.0f + 0.5f),
                .rail_samples = (uint16_t)accumulator->rail_hits,
            };
        }
    }
    const uint32_t next_chunk = acquisition->next_chunk;
    *acquisition = (BeaconAcquisition){.next_chunk = next_chunk, .have_chunk = true};
    return BEACON_WINDOW_READY;
}
