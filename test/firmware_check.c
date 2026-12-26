#include "beacon.h"
#ifdef TEST_WEAK_GUARD
#include "weak_bearing_guard.h"
#endif
#ifdef TEST_WINDOW_EDGE
#include "optical_edge.h"
#endif
#ifdef TEST_STREAM_STAGGER
#include "stagger_150k.h"
#endif
#include "drive_control.h"
#include "field_limit.h"
#include "head_battery.h"
#include "head_link.h"
#include "imu.h"
#include "mission.h"
#include "navigation.h"
#include "rt1186_navigation_bench.h"
#include "observation_link.h"
#include "params.h"
#include "wheel_drive.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef TEST_FINISH_BATCH
static const char *trace_layout;
static unsigned trace_order;
#endif
#define PI 3.14159265358979323846
#define SESSION 0x78123456u

/* Legacy sweeps used matching 0.25 rad on both sides. Preserve those
 * traces unless the physical and programmed yaw are supplied as a pair. */
#ifdef TEST_MOUNT_DEG
#define HEAD_MOUNT_RAD (TEST_MOUNT_DEG * PI / 180.0)
#define HEAD_CONFIG_RAD ((float)(TEST_CALIBRATED_DEG * PI / 180.0))
#else
#define HEAD_MOUNT_RAD 0.25
#define HEAD_CONFIG_RAD 0.25f
#endif
#ifndef TEST_EMITTER_M
#define TEST_EMITTER_M 0.015
#endif

void check_si24_link(void);

static BeaconCalibration calibration;
static uint16_t samples[BEACON_CHANNELS][BEACON_SAMPLES];
static uint32_t noise_state = 12345;
static double course_background = 18.0;

static void prepare_calibration(void)
{
    calibration.min_amplitude_counts = 12.0f;
    calibration.min_tone_fraction = 0.54f;
    calibration.min_directionality = 0.55f;
    for (unsigned channel = 0; channel < BEACON_CHANNELS; ++channel) {
        calibration.channels[channel].azimuth_rad = (float)(2.0 * PI * channel / BEACON_CHANNELS);
        calibration.channels[channel].gain_correction = 1.0f;
    }
}

/* Synthetic, broad photodiode patterns with interleaved ADC phase offsets. */
static void synthesize_channels(double direction, double frequency, double amplitude,
                                double phase, double background, bool diffuse, unsigned shell_mask,
                                const double *response)
{
    double carrier[BEACON_SAMPLES];
    double interference[BEACON_SAMPLES];
    const double step = 2.0 * PI / BEACON_SAMPLE_HZ;
    for (unsigned i = 0; i < BEACON_SAMPLES; ++i) {
        carrier[i] = cos(phase + step * frequency * i);
        interference[i] = cos(step * 10000.0 * i) * background;
    }
    for (unsigned channel = 0; channel < BEACON_CHANNELS; ++channel) {
        const double alignment = response ? response[channel] : cos(direction - calibration.channels[channel].azimuth_rad);
        double magnitude = amplitude * (diffuse ? 1.0 : fmax(0.0, alignment));
#ifdef TEST_SWEEP_SHELL_RETENTION
        if (shell_mask & (1u << channel)) {
            magnitude *= TEST_SWEEP_SHELL_RETENTION;
        }
#else
        (void)shell_mask;
#endif
        for (unsigned i = 0; i < BEACON_SAMPLES; ++i) {
            noise_state = 1664525u * noise_state + 1013904223u;
            const double noise = (double)((noise_state >> 24) & 15u) - 7.0;
            const unsigned channel_phase = (i + channel) % BEACON_SAMPLES;
            const double adc = 2048.0 + magnitude * carrier[channel_phase] + interference[i] + noise;
            samples[channel][i] = (uint16_t)lround(fmax(0.0, fmin(4095.0, adc)));
        }
    }
}

static void synthesize(double direction, double frequency, double amplitude,
                       double phase, double background, bool diffuse)
{
    synthesize_channels(direction, frequency, amplitude, phase, background, diffuse, 0u, NULL);
}

#ifdef TEST_SWEEP_SHELL_RETENTION
static unsigned shell_crossing_mask(double lamp_x_m, double lamp_y_m, double pitch, double correction,
                                    double *response)
{
    static const double windows[][3] = TEST_SWEEP_HEAD_WINDOWS;
    _Static_assert(sizeof windows / sizeof windows[0] == BEACON_CHANNELS, "Missing optical window geometry");
    const double c = cos(pitch + correction), s = sin(pitch + correction);
    const double pivot = TEST_SWEEP_PIVOT_M;
    const double tx = pivot * (s - sin(pitch)), tz = pivot * (cos(pitch) - c);
    const double radius = TEST_SWEEP_SHELL_RADIUS_M;
    const double lamp_z = TEST_EMITTER_M - radius;
    unsigned mask = 0u;
    for (unsigned ch = 0; ch < BEACON_CHANNELS; ++ch) {
        /* The pivot follows the magnetic base. Only the board counter-rotates. */
        const double x = c * windows[ch][0] - s * windows[ch][2] + tx;
        const double y = windows[ch][1];
        const double z = s * windows[ch][0] + c * windows[ch][2] + tz;
        const double dx = lamp_x_m - x, dy = lamp_y_m - y, dz = lamp_z - z;
        const double squared_length = dx * dx + dy * dy + dz * dz;
#ifdef TEST_SWEEP_HALF_ANGLE
        const double az = calibration.channels[ch].azimuth_rad;
        const double projected = (dx * c + dz * s) * cos(az) + dy * sin(az);
        const double exponent = log(0.5) / log(cos(TEST_SWEEP_HALF_ANGLE * PI / 180.0));
        response[ch] = pow(fmax(0.0, fmin(1.0, projected / sqrt(squared_length))), exponent);
#ifdef TEST_WINDOW_EDGE
        if (projected > 0 && board_shadow(ch,1000*(dx*c+dz*s),1000*dy,1000*(dz*c-dx*s)))
            response[ch] *= TEST_SHADOW_RETAINED;
#endif
#else
        (void)response;
#endif
        const double u = fmax(0.0, fmin(1.0, -(x * dx + y * dy + z * dz) / squared_length));
        const double closest_x = x + u * dx, closest_y = y + u * dy, closest_z = z + u * dz;
        if (closest_x * closest_x + closest_y * closest_y + closest_z * closest_z < radius * radius) {
            mask |= 1u << ch;
        }
    }
    return mask;
}
#endif

static BeaconObservation observe(void)
{
    const uint16_t (*input)[BEACON_SAMPLES] = (const uint16_t (*)[BEACON_SAMPLES])samples;
    return beacon_observe(input, &calibration);
}

#ifdef TEST_WEAK_CARRIER
BeaconObservation weak_carrier(const uint16_t input[BEACON_CHANNELS][BEACON_SAMPLES],
                               const BeaconCalibration *settings, BeaconObservation primary);
#endif

#ifdef TEST_RATE150
static uint16_t optical150[600*8];
#ifdef TEST_STREAM_REASONS
extern const char *stream150_reason;
static double model_peak, model_neighbor;
#endif
BeaconObservation stream150(const uint16_t *samples, const BeaconCalibration *cal);
static BeaconObservation optical_observe(void)
{
    return stream150(optical150, &calibration);
}
#elif defined(TEST_SWEEP_UART_PHASE) || defined(TEST_WEAK_CARRIER)
static BeaconObservation optical_observe(void)
{
    const BeaconObservation primary = observe();
#ifdef TEST_WEAK_CARRIER
    return weak_carrier((const uint16_t (*)[BEACON_SAMPLES])samples, &calibration, primary);
#else
    return primary;
#endif
}
#endif

#ifdef TEST_SWEEP_SWITCH_SPLICE
static BeaconObservation observe_lamp_switch(double prior_bearing, double prior_amplitude, double phase)
{
    /* Construct a conservative straddling window as two equal halves.
     * Preserve the PRNG state for the next normal observation in a paired run. */
    uint16_t incoming[BEACON_CHANNELS][BEACON_SAMPLES / 2];
    const uint32_t next_noise = noise_state;
    for (unsigned ch = 0; ch < BEACON_CHANNELS; ++ch) {
        memcpy(incoming[ch], &samples[ch][BEACON_SAMPLES / 2], sizeof incoming[ch]);
    }
    synthesize(prior_bearing, 40000.0, prior_amplitude, phase, 18.0, false);
    for (unsigned ch = 0; ch < BEACON_CHANNELS; ++ch) {
        memcpy(&samples[ch][BEACON_SAMPLES / 2], incoming[ch], sizeof incoming[ch]);
    }
    noise_state = next_noise;
    return observe();
}
#endif

static void fill_adc_words(uint32_t words[BEACON_DMA_WORDS], unsigned scan_start)
{
    for (unsigned scan = 0; scan < BEACON_DMA_SCANS; ++scan) {
        for (unsigned channel = 0; channel < BEACON_CHANNELS; ++channel) {
            /* From MCXA153 RESFIFO: VALID, CMDSRC, LOOPCNT, then 12-bit D. */
            const uint32_t tag = channel < 7 ? 0x81000000u | (channel << 20) : 0x82000000u;
            words[scan * BEACON_CHANNELS + channel] = tag | ((uint32_t)samples[channel][scan_start + scan] << 3);
        }
    }
}

static BeaconObservation acquire_window(uint32_t first_chunk, BeaconDiagnostics *diagnostics)
{
    BeaconAcquisition acquisition = {0};
    BeaconObservation result = {0};
    uint32_t words[BEACON_DMA_WORDS];
    for (unsigned i = 0; i < BEACON_SAMPLES / BEACON_DMA_SCANS; ++i) {
        fill_adc_words(words, i * BEACON_DMA_SCANS);
        const BeaconCaptureStatus expected = (i + 1) * BEACON_DMA_SCANS == BEACON_SAMPLES
                                           ? BEACON_WINDOW_READY : BEACON_ACQUIRING;
        assert(beacon_acquire(&acquisition, words, first_chunk + i, false, &calibration, &result, diagnostics) == expected);
        assert(expected == BEACON_WINDOW_READY || !result.detected);
    }
    return result;
}

static void check_adc_queue_failures(void)
{
    uint32_t words[BEACON_DMA_WORDS];
    BeaconAcquisition acquisition = {0};
    BeaconObservation result;
    synthesize(0.6, 40000.0, 260.0, 0.5, 20.0, false);
    fill_adc_words(words, 0);
    assert(beacon_acquire(&acquisition, words, 1, false, &calibration, &result, NULL) == BEACON_ACQUIRING);
    assert(beacon_acquire(&acquisition, words, 3, false, &calibration, &result, NULL) == BEACON_WINDOW_DISCARDED);
    assert(!result.detected && acquisition.scans == 0);
    assert(beacon_acquire(&acquisition, words, 4, false, &calibration, &result, NULL) == BEACON_ACQUIRING);
    assert(beacon_acquire(&acquisition, words, 5, true, &calibration, &result, NULL) == BEACON_WINDOW_DISCARDED);
    assert(!result.detected && acquisition.scans == 0);
    for (unsigned fault = 0; fault < 5; ++fault) {
        const uint32_t corruptions[] = {0x80000000u, 0x01000000u, 0x00100000u, 0x00010000u, 0x00008000u};
        const unsigned last_sample = BEACON_DMA_WORDS - 2;
        words[last_sample] ^= corruptions[fault];
        assert(beacon_acquire(&acquisition, words, 0, false, &calibration, &result, NULL) == BEACON_WINDOW_DISCARDED);
        assert(!result.detected && acquisition.scans == 0);
        words[last_sample] ^= corruptions[fault];
    }
    for (unsigned i = 0; i < BEACON_SAMPLES / BEACON_DMA_SCANS; ++i) {
        fill_adc_words(words, i * BEACON_DMA_SCANS);
        const BeaconCaptureStatus status = beacon_acquire(&acquisition, words, 10u + i, false, &calibration, &result, NULL);
        assert(status == ((i + 1) * BEACON_DMA_SCANS == BEACON_SAMPLES ? BEACON_WINDOW_READY : BEACON_ACQUIRING));
    }
    assert(result.detected);
    assert(beacon_acquire(&acquisition, words, 32, false, &calibration, &result, NULL) == BEACON_WINDOW_DISCARDED);
    assert(!result.detected && result.peak_counts == 0.0f);
    assert(acquire_window(UINT32_MAX - 3u, NULL).detected);
    puts("ADC DMA: 20-chunk window, wrap, missing chunks, overflow and invalid FIFO tags");
}

static void check_adc_diagnostics(void)
{
    for (unsigned i = 0; i < BEACON_SAMPLES; ++i) {
        for (unsigned channel = 0; channel < 7; ++channel) {
            const unsigned mean = 2000u + channel * 10u;
            const unsigned peak = channel < 6 ? 100u + channel * 12u : 0u;
            samples[channel][i] = (uint16_t)(i % 4 == 0 ? mean + peak : i % 4 == 2 ? mean - peak : mean);
        }
        samples[7][i] = i % 4 == 0 ? 4095 : i % 4 == 2 ? 0 : 2047;
    }
    BeaconDiagnostics diagnostics;
    (void)acquire_window(1u, &diagnostics);
    for (unsigned channel = 0; channel < 7; ++channel) {
        const BeaconChannelReading reading = diagnostics.channels[channel];
        assert(reading.mean_counts == 2000u + channel * 10u);
        assert(reading.carrier_peak_counts == (channel < 6 ? 100u + channel * 12u : 0u));
        assert(reading.tone_permille == (channel < 6 ? 1000u : 0u) && reading.rail_samples == 0u);
    }
    assert(diagnostics.channels[7].mean_counts == 2047u && diagnostics.channels[7].carrier_peak_counts == 2048u);
    assert(diagnostics.channels[7].rail_samples == BEACON_SAMPLES / 2u);
    uint8_t bytes[BEACON_DIAGNOSTIC_FRAME_SIZE];
    beacon_diagnostics_encode(&diagnostics, 0x76543210u, 3700u, bytes);
    const uint8_t prefix[] = {0xd2, 0xa6, 0x10, 0x32, 0x54, 0x76, 0xd0, 0x07, 0x64, 0, 0xe8, 3, 0, 0};
    assert(memcmp(bytes, prefix, sizeof prefix) == 0);
    assert(bytes[70] == 0x74 && bytes[71] == 0x0e);
    puts("Optical diagnostics: eight channel means, amplitude, tone ratio, clipping and UART layout");
}

static void check_head_battery(void)
{
    HeadBattery battery = {0};
    assert(!head_battery_update(&battery, true, 2140u));
    assert(battery.estimated_mv == 3448u && !head_battery_update(&battery, true, 2400u));

    battery = (HeadBattery){0};
    assert(head_battery_update(&battery, true, 2141u) && battery.estimated_mv == 3450u);
    assert(head_battery_update(&battery, true, 2400u) && battery.estimated_mv == 3867u);
    assert(head_battery_update(&battery, true, 2047u));
    assert(head_battery_update(&battery, true, 2047u));
    assert(head_battery_update(&battery, true, 2048u) && battery.consecutive_low == 0u);
    assert(head_battery_update(&battery, true, 2047u));
    assert(head_battery_update(&battery, true, 2047u));
    assert(!head_battery_update(&battery, true, 2047u));
    assert(battery.estimated_mv == 3298u && !head_battery_update(&battery, true, 2400u));

    battery = (HeadBattery){0};
    assert(!head_battery_update(&battery, false, 2400u) && battery.estimated_mv == 0u);
    battery = (HeadBattery){0};
    assert(!head_battery_update(&battery, true, 3000u) && battery.estimated_mv > 4400u);
    battery = (HeadBattery){0};
    assert(!head_battery_update(&battery, true, 4096u) && battery.estimated_mv == 0u);
    puts("Head battery: startup threshold, three sustained lows, recovery before threshold, latched trip and invalid ADC");
}

static void check_carrier_persistence(void)
{
    const uint32_t saved_noise_state = noise_state;
    /* A strong 40 kHz interference burst can dominate the total window
     * energy. The beacon must persist within the window to provide a bearing. */
    for (unsigned blocks = 1; blocks <= BEACON_BLOCKS; ++blocks) {
        for (unsigned start = 0; start <= BEACON_BLOCKS - blocks; ++start) {
            synthesize(0.0, 40000.0, 720.0, 0.4, 10.0, false);
            for (unsigned channel = 0; channel < BEACON_CHANNELS; ++channel) {
                for (unsigned i = 0; i < BEACON_SAMPLES; ++i) {
                    const unsigned block = i / BEACON_BLOCK_SAMPLES;
                    if (block < start || block >= start + blocks) {
                        samples[channel][i] = 2048;
                    }
                }
            }
            const bool persistent = blocks >= 3u;
            assert(observe().detected == persistent);
            assert(acquire_window(1u, NULL).detected == persistent);
        }
    }
    synthesize(0.0, 40000.0, 200.0, 0.4, 10.0, false);
    const BeaconObservation baseline = observe();
    assert(baseline.detected);
    for (unsigned i = 0; i < 2u * BEACON_BLOCK_SAMPLES; ++i) {
        samples[2][i] = i % 4 == 0 ? 3250u : i % 4 == 2 ? 850u : 2050u;
    }
    const BeaconObservation mixed = acquire_window(1u, NULL);
    assert(mixed.detected && mixed.bearing_rad == baseline.bearing_rad);
    noise_state = saved_noise_state;
    puts("Optical carrier: rejects one or two isolated 1 ms blocks and keeps bearing under a brief side burst");
}

static void check_optical_detection(void)
{
    double worst_deg = 0.0;
    const double frequencies[] = {39750.0, 40000.0, 40250.0};
    for (size_t frequency = 0; frequency < sizeof frequencies / sizeof frequencies[0]; ++frequency) {
        for (int deg = -180; deg < 180; ++deg) {
            const double angle = deg * PI / 180.0;
            synthesize(angle, frequencies[frequency], 260.0, angle + 0.3, 22.0, false);
            BeaconObservation observation = observe();
            assert(observation.detected);
            const BeaconObservation streamed = acquire_window(1u, NULL);
            assert(streamed.detected && streamed.bearing_rad == observation.bearing_rad &&
                   streamed.peak_counts == observation.peak_counts &&
                   streamed.directionality == observation.directionality);
            double error_deg = fabs(remainder(observation.bearing_rad - angle, 2.0 * PI)) * 180.0 / PI;
            worst_deg = fmax(worst_deg, error_deg);
        }
    }
    assert(worst_deg < 8.0);
    synthesize(0.0, 10000.0, 800.0, 0.2, 70.0, false);
    assert(!observe().detected);
    assert(!acquire_window(1u, NULL).detected);
    synthesize(0.0, 40000.0, 140.0, 0.4, 50.0, true);
    assert(!observe().detected);
    synthesize(0.0, 40000.0, 0.0, 0.0, 0.0, false);
    assert(!observe().detected);
    for (unsigned i = 0; i < BEACON_SAMPLES; ++i) {
        samples[0][i] = i % 4 == 0 ? 4095 : i % 4 == 2 ? 0 : 2048;
    }
    assert(!observe().detected);
    assert(!acquire_window(1u, NULL).detected);
    synthesize(0.2, 40000.0, 260.0, 0.3, 10.0, false);
    assert(observe().detected);
    for (unsigned i = 0; i < BEACON_SAMPLES; ++i) {
        samples[0][i] = i % 4 == 0 ? 4095 : i % 4 == 2 ? 0 : 2048;
    }
    /* Clean neighbours alone would return a high-quality but displaced bearing. */
    assert(!observe().detected && !acquire_window(1u, NULL).detected);
    for (unsigned i = 0; i < BEACON_SAMPLES; ++i) {
        samples[0][i] = 4095;
    }
    assert(!observe().detected && !acquire_window(1u, NULL).detected);
    synthesize(0.2, 40000.0, 260.0, 0.3, 10.0, false);
    const BeaconObservation clear = observe();
    for (unsigned i = 0; i < BEACON_SAMPLES; ++i) {
        samples[4][i] = 4095;
    }
    const BeaconObservation backlit = acquire_window(1u, NULL);
    assert(backlit.detected && backlit.bearing_rad == clear.bearing_rad);
    puts("Optical clipping: reject clipped carrier or forward blind sector, retain clear bearing with rear DC clipping");
    printf("Optical: 1080 bearings at 39.75/40/40.25 kHz, worst synthetic error %.2f deg\n", worst_deg);
    check_adc_queue_failures();
    check_adc_diagnostics();
    check_head_battery();
    check_carrier_persistence();
}

static void check_optical_aliases(void)
{
    const uint32_t saved_noise_state = noise_state;
    const double alias_frequencies[] = {120000.0, 200000.0};
    for (size_t i = 0; i < sizeof alias_frequencies / sizeof alias_frequencies[0]; ++i) {
        /* After sampling, either input can look like a persistent 40 kHz carrier.
         * The analog frontend must attenuate them before they reach the ADC. */
        synthesize(0.2, alias_frequencies[i], 80.0, 0.4, 0.0, false);
        const BeaconObservation observation = acquire_window(1u, NULL);
        assert(observation.detected);
        assert(fabs(remainder(observation.bearing_rad - 0.2, 2.0 * PI)) < 0.14);
        synthesize(0.2, alias_frequencies[i], 6.0, 0.4, 0.0, false);
        assert(!acquire_window(1u, NULL).detected);
    }
    noise_state = saved_noise_state;
    puts("Optical aliasing: 120/200 kHz can appear as a valid 40 kHz carrier above the ADC threshold");
}

static void check_bearing_consistency(void)
{
    const uint32_t saved_noise = noise_state;
    uint16_t first[BEACON_CHANNELS][BEACON_SAMPLES];
    unsigned stable = 0, rejected = 0, ghosts = 0;
    for (unsigned phase = 0; phase < 12u; ++phase) {
        const double offset = phase * PI / 6.0;
        for (int angle = -180; angle < 180; angle += 30) {
            synthesize(angle * PI / 180.0, 39750.0 + 250.0 * (phase % 3u), 160.0, offset, 18.0, false);
            const BeaconObservation plain = observe();
            calibration.check_bearing_consistency = true;
            BeaconObservation checked = acquire_window(0u, NULL);
            assert(plain.detected && checked.detected && plain.bearing_rad == checked.bearing_rad);
            for (unsigned ch = 0; ch < BEACON_CHANNELS; ++ch) {
                for (unsigned s = BEACON_BLOCK_SAMPLES; s < 2u * BEACON_BLOCK_SAMPLES; ++s) {
                    samples[ch][s] = 2048u;
                }
            }
            checked = acquire_window(0u, NULL);
            assert(checked.detected);
            calibration.check_bearing_consistency = false;
            ++stable;
        }

        /* At a 60 degree handover, the two lights share a diode. It is
         * illuminated in every block and can create a spurious midpoint. */
        synthesize(-PI / 3.0, 40000.0, 290.0, offset, 10.0, false);
        memcpy(first, samples, sizeof first);
        synthesize(PI / 3.0, 40000.0, 290.0, offset, 10.0, false);
        for (unsigned ch = 0; ch < BEACON_CHANNELS; ++ch) {
            memcpy(samples[ch], first[ch], 2u * BEACON_BLOCK_SAMPLES * sizeof samples[ch][0]);
        }
        const BeaconObservation mixed = observe();
        if (mixed.detected && fabsf(mixed.bearing_rad) < 0.5f) ++ghosts;
        calibration.check_bearing_consistency = true;
        assert(!observe().detected && !acquire_window(0u, NULL).detected);
        calibration.check_carrier_phase = true;
        assert(!acquire_window(0u, NULL).detected);
        calibration.check_carrier_phase = false;
        calibration.check_bearing_consistency = false;
        ++rejected;
    }
    assert(ghosts == rejected);
    noise_state = saved_noise;
    printf("Optical bearing: %u stable cases kept with one blank block, %u mixed-light false bearings rejected\n",
           stable, rejected);
}

#ifdef TEST_WEAK_CARRIER
static void check_weak_carrier(void)
{
    const uint32_t saved_noise = noise_state;
    const BeaconCalibration saved = calibration;
    calibration.check_carrier_phase = true;
    unsigned tracked = 0, absent = 0, pulses = 0, aliases = 0;
    uint16_t prior[BEACON_CHANNELS][BEACON_SAMPLES];
    for (unsigned p = 0; p < 32; ++p) {
        const double a = p * PI / 16.0;
        for (int offset = -250; offset <= 250; offset += 250) {
            synthesize(a, 40000.0 + offset, 7.0, a, 18.0, false);
            assert(!observe().detected);
            const BeaconObservation result = optical_observe();
            assert(result.detected && fabs(remainder(result.bearing_rad - a, 2.0 * PI)) <= PI / 8.0);
            ++tracked;
        }
        synthesize(a, 40000.0, 80.0, a, 18.0, false);
        const BeaconObservation original = observe(), preserved = optical_observe();
        assert(original.detected && preserved.detected && original.bearing_rad == preserved.bearing_rad &&
               original.directionality == preserved.directionality && original.peak_counts == preserved.peak_counts);
        synthesize(a, 40000.0, 7.0, a, 18.0, false);
        samples[7][100] = 4095;
        assert(!optical_observe().detected);
        synthesize(a, 40000.0, 7.0, a, 18.0, true);
        assert(!optical_observe().detected);
        synthesize(0.0, 40000.0, 7.0, a, 18.0, false);
        for (unsigned ch = 1; ch < BEACON_CHANNELS; ++ch) {
            for (unsigned i = 0; i < BEACON_SAMPLES; ++i) samples[ch][i] = 2048;
        }
        assert(!optical_observe().detected);
        for (unsigned width = 1; width < 16; ++width) {
            for (unsigned height = 8; height <= 1024; height *= 2) {
                synthesize(0, 40000, 0, 0, 0, false);
                for (unsigned ch = 0; ch < 3; ++ch) {
                    for (unsigned i = 0; i < BEACON_SAMPLES; ++i) {
                        if ((i + ch + p) % 16 < width) samples[ch][i] += (uint16_t)height;
                    }
                }
                assert(!optical_observe().detected);
                ++pulses;
            }
        }
        for (unsigned n = 0; n < 128; ++n) {
            synthesize(a, 40000, 0, a, n, false);
            assert(!optical_observe().detected);
            ++absent;
        }
        const double other[] = {20000, 30000, 39500, 40500, 50000, 80000};
        for (unsigned i = 0; i < sizeof other / sizeof other[0]; ++i) {
            synthesize(a, other[i], 9.0, a, 18, false);
            assert(!optical_observe().detected);
        }
        /* An out-of-band source can land in the exact same sampled bin. */
        for (unsigned f = 120000; f <= 200000; f += 80000) {
            synthesize(a, f, 7.0, a, 18, false);
            aliases += optical_observe().detected;
        }
        for (unsigned split = 1; split < BEACON_BLOCKS; ++split) {
            synthesize(a, 40000.0, 7.0, a, 18.0, false);
            memcpy(prior, samples, sizeof prior);
            synthesize(a + PI, 40000.0, 7.0, a, 18.0, false);
            for (unsigned ch = 0; ch < BEACON_CHANNELS; ++ch) {
                memcpy(samples[ch], prior[ch], split * BEACON_BLOCK_SAMPLES * sizeof samples[ch][0]);
            }
            assert(!optical_observe().detected);
        }
    }
    printf("Weak carrier: %u tracked, %u dark and %u PWM rejected, %u/64 aliases detected\n",
           tracked, absent, pulses, aliases);
    noise_state = saved_noise;
    calibration = saved;
}
#endif

#if defined(HEAD_BENCH_REJECT_10K)
static void check_trigger_rejection(void)
{
    const uint32_t state = noise_state;
    const BeaconCalibration saved = calibration;
    calibration.check_carrier_phase = true;
    unsigned dark = 0, tracked = 0;
    for (unsigned phase = 0; phase < 16; ++phase) {
        for (unsigned width = 0; width < 16; ++width) {
            /* An isolated detector can give maximum directionality. Model a
             * sinusoid and all nonconstant pulse widths of the trigger. */
            synthesize(0.0, 40000.0, 0.0, 0.0, 0.0, false);
            for (unsigned i = 0; i < BEACON_SAMPLES; ++i) {
                const unsigned p = (i + phase) % 16u;
                const double counts = width == 0u ? 950.0 * sin(PI * p / 8.0) :
                                      (p < width ? 950.0 : -950.0);
                samples[0][i] = (uint16_t)lround(samples[0][i] + counts);
            }
            assert(!observe().detected && !acquire_window(0u, NULL).detected);
            ++dark;
        }
        for (int offset = -250; offset <= 250; offset += 250) {
            synthesize(0.0, 40000.0 + offset, 18.0, phase * PI / 8.0, 0.0, false);
            for (unsigned ch = 0; ch < BEACON_CHANNELS; ++ch) {
                for (unsigned i = 0; i < BEACON_SAMPLES; ++i) {
                    const double trigger = 18.0 * sin(PI * (i + phase + ch) / 8.0);
                    samples[ch][i] = (uint16_t)lround(samples[ch][i] + trigger);
                }
            }
            BeaconDiagnostics diagnostics;
            const BeaconObservation batch = observe();
            const BeaconObservation dma = acquire_window(UINT32_MAX - 8u, &diagnostics);
            assert(batch.detected && dma.detected && dma.bearing_rad == batch.bearing_rad);
            assert(diagnostics.channels[0].tone_permille < 540u);
            ++tracked;
        }
    }
    /* A rejected adjacent frequency must not benefit from removing
     * unrelated energy. Preserve the raw threshold on other noise. */
    synthesize(0.0, 40000.0, 18.0, 0.0, 0.0, false);
    for (unsigned ch = 0; ch < BEACON_CHANNELS; ++ch) {
        for (unsigned i = 0; i < BEACON_SAMPLES; ++i) {
            samples[ch][i] = (uint16_t)lround(samples[ch][i] + 30.0 * cos(PI * i / 4.0));
        }
    }
    assert(!observe().detected && !acquire_window(0u, NULL).detected);
    synthesize(0.0, 40000.0, 6.0, 0.0, 18.0, false);
    assert(!observe().detected && !acquire_window(0u, NULL).detected);
    calibration = saved;
    noise_state = state;
    printf("Trigger rejection: %u trigger-only windows rejected, %u weak carriers recovered by DMA and batch\n",
           dark, tracked);
}
#endif

static void check_carrier_phase(void)
{
    const uint32_t saved_noise = noise_state;
    const double band[] = {39750.0, 40000.0, 40250.0};
    const double rejected[] = {39620.0, 40380.0, 119620.0, 120380.0, 199620.0, 200380.0};
    unsigned pass = 0, fail = 0;
    for (unsigned phase = 0; phase < 12; ++phase) {
        for (int bearing = -180; bearing < 180; bearing += 30) {
            for (unsigned i = 0; i < sizeof band / sizeof band[0]; ++i) {
                const double direction = bearing * PI / 180.0;
                synthesize(direction, band[i], 100.0, phase * PI / 6.0, 12.0, false);
                const BeaconObservation before = acquire_window(0u, NULL);
                calibration.check_carrier_phase = true;
                const BeaconObservation after = acquire_window(0u, NULL);
                const BeaconObservation batch = observe();
                calibration.check_carrier_phase = false;
                assert(before.detected && after.detected && batch.detected &&
                       fabsf(after.bearing_rad - before.bearing_rad) < 0.002f && batch.bearing_rad == after.bearing_rad);
                ++pass;
            }
        }
        for (unsigned i = 0; i < sizeof rejected / sizeof rejected[0]; ++i) {
            synthesize(0.1, rejected[i], 380.0, phase * PI / 6.0, 9.0, false);
            assert(observe().detected);
            calibration.check_carrier_phase = true;
            assert(!observe().detected && !acquire_window(0u, NULL).detected);
            calibration.check_carrier_phase = false;
            ++fail;
        }
    }
    for (unsigned block = 0; block < BEACON_BLOCKS; ++block) {
        synthesize(0.0, 40250.0, 150.0, 0.1, 15.0, false);
        for (unsigned channel = 0; channel < BEACON_CHANNELS; ++channel) {
            for (unsigned i = block * BEACON_BLOCK_SAMPLES; i < (block + 1u) * BEACON_BLOCK_SAMPLES; ++i) {
                samples[channel][i] = 2048u;
            }
        }
        calibration.check_carrier_phase = true;
        assert(acquire_window(0u, NULL).detected);
        calibration.check_carrier_phase = false;
    }
    for (int angle_deg = -180; angle_deg < 180; angle_deg += 45) {
        const double angle = angle_deg * PI / 180.0;
        const unsigned front = (unsigned)((angle_deg + 360) % 360 / 45);
        const unsigned rear = (front + 4u) % BEACON_CHANNELS;
        synthesize(angle, 40000.0, 260.0, 0.3, 10.0, false);
        calibration.check_carrier_phase = true;
        const BeaconObservation baseline = observe();
        assert(baseline.detected);
        for (unsigned i = 0; i < BEACON_SAMPLES; ++i) {
            const double tone = 2048.0 + 3000.0 * cos(2.0 * PI * 40390.0 * i / BEACON_SAMPLE_HZ);
            samples[rear][i] = (uint16_t)lround(fmin(4095.0, fmax(0.0, tone)));
        }
        const BeaconObservation with_rear_clip = acquire_window(0u, NULL);
        assert(with_rear_clip.detected && fabsf(with_rear_clip.bearing_rad - baseline.bearing_rad) < 0.002f);
        calibration.check_carrier_phase = false;
        assert(!observe().detected);

        for (unsigned i = 0; i < BEACON_SAMPLES; ++i) {
            samples[front][i] = samples[rear][i];
            samples[rear][i] = 2048u;
        }
        calibration.check_carrier_phase = true;
        assert(!observe().detected && !acquire_window(0u, NULL).detected);
        for (unsigned i = 0; i < BEACON_SAMPLES; ++i) {
            samples[rear][i] = i % 4u == 0u ? 4095u : i % 4u == 2u ? 0u : 2048u;
        }
        assert(!observe().detected);
        calibration.check_carrier_phase = false;
    }
    /* Exactly aliased carriers remain indistinguishable at the ADC pins. */
    synthesize(0.1, 120000.0, 200.0, 0.3, 10.0, false);
    calibration.check_carrier_phase = true;
    assert(acquire_window(0u, NULL).detected);
    calibration.check_carrier_phase = false;
    noise_state = saved_noise;
    printf("Optical carrier phase: %u in-band cases kept, %u nearby or off-alias carriers rejected\n", pass, fail);
}

#if defined(HEAD_BENCH_ALIAS_DIAGNOSTIC)
static void check_alias_diagnostic(void)
{
    calibration.min_tone_fraction = 0.48f;
    const double pass[] = {39750.0, 40000.0, 40250.0};
    const double rejected[] = {119750.0, 120000.0, 120250.0, 199750.0, 200000.0, 200250.0};
    for (unsigned phase = 0; phase < 12; ++phase) {
        const double offset = phase * PI / 6.0;
        for (int bearing = -180; bearing < 180; bearing += 30) {
            const double direction = bearing * PI / 180.0;
            for (unsigned i = 0; i < sizeof pass / sizeof pass[0]; ++i) {
                synthesize(direction, pass[i], 100.0, offset, 12.0, false);
                BeaconDiagnostics diagnostics;
                const BeaconObservation expected = observe();
                const BeaconObservation actual = acquire_window(0u, &diagnostics);
                assert(expected.detected && actual.detected && actual.bearing_rad == expected.bearing_rad);
                assert(diagnostics.channels[0].mean_counts > 2040u && diagnostics.channels[0].mean_counts < 2056u);
            }
        }
        for (unsigned i = 0; i < sizeof rejected / sizeof rejected[0]; ++i) {
            synthesize(0.1, rejected[i], 450.0, offset, 12.0, false);
            assert(!observe().detected && !acquire_window(0u, NULL).detected);
        }
        /* This rate instead aliases 60 kHz. Compare with 160 kS/s. */
        synthesize(0.1, 60000.0, 450.0, offset, 12.0, false);
        assert(acquire_window(0u, NULL).detected);
    }
    puts("100 kS/s optical diagnostic: 432 wanted cases kept, 72 cases near 120/200 kHz rejected");
}
#endif

static void check_packets(void)
{
    HeadFrame source = {
        .session = SESSION, .sequence = 65534, .sample_age_ms = 23,
        .bearing_cdeg = -1070, .range_mm = 777, .quality = 91, .detected = true
    };
    const uint8_t golden[HEAD_FRAME_SIZE] = {
        0x11, 0x5b, 0x56, 0x34, 0x12, 0x78, 0xfe, 0xff, 0x17, 0x00,
        0xd2, 0xfb, 0x09, 0x03, 0x6a, 0x63
    };
    uint8_t bytes[HEAD_FRAME_SIZE];
    HeadFrame decoded;
    assert(head_frame_encode(&source, bytes));
    assert(memcmp(bytes, golden, sizeof golden) == 0);
    assert(head_frame_decode(golden, sizeof golden, &decoded));
    assert(decoded.session == source.session && decoded.sequence == source.sequence);
    assert(decoded.bearing_cdeg == source.bearing_cdeg && decoded.range_mm == source.range_mm);
    for (size_t size = 0; size < HEAD_FRAME_SIZE; ++size) {
        assert(!head_frame_decode(golden, size, &decoded));
    }
    for (size_t i = 0; i < sizeof bytes; ++i) {
        for (unsigned bit = 0; bit < 8; ++bit) {
            bytes[i] ^= (uint8_t)(1u << bit);
            assert(!head_frame_decode(bytes, sizeof bytes, &decoded));
            bytes[i] ^= (uint8_t)(1u << bit);
        }
    }
    source.bearing_cdeg = 20000;
    assert(!head_frame_encode(&source, bytes));
    puts("Packet: golden vector, 16 truncated lengths, all 128 single-bit corruptions");
}

static unsigned accept_stream(HeadByteStream *stream, BodyMission *mission,
                              const uint8_t *bytes, size_t length, uint32_t time_ms)
{
    unsigned accepted = 0;
    for (size_t i = 0; i < length; ++i) {
        const uint8_t *frame = head_stream_push(stream, bytes[i]);
        if (frame && body_mission_receive(mission, frame, HEAD_FRAME_SIZE, time_ms)) {
            ++accepted;
        }
    }
    return accepted;
}

static void check_stream_recovery(void)
{
    HeadByteStream stream = {0};
    BodyMission mission;
    body_mission_init(&mission, SESSION, 0);
    HeadFrame detected = {.session = SESSION, .sequence = 65534, .detected = true,
                          .bearing_cdeg = -1720, .quality = 80, .sample_age_ms = 2};
    uint8_t bytes[HEAD_FRAME_SIZE];
    const uint8_t noise[] = {0xf3, 0x10, 0x11, 0x42};
    assert(accept_stream(&stream, &mission, noise, sizeof noise, 0) == 0);
    assert(head_frame_encode(&detected, bytes));
    assert(accept_stream(&stream, &mission, bytes, 9, 1) == 0);
    assert(accept_stream(&stream, &mission, bytes, sizeof bytes, 4) == 1);
    assert(stream.bad_candidates > 0 && mission.lock_frames == 1u);

    detected.sequence = 65535;
    assert(head_frame_encode(&detected, bytes));
    bytes[10] ^= 0x01u;
    assert(accept_stream(&stream, &mission, bytes, sizeof bytes, 8) == 0);
    bytes[10] ^= 0x01u;
    assert(accept_stream(&stream, &mission, bytes, sizeof bytes, 12) == 1);
    assert(accept_stream(&stream, &mission, bytes, sizeof bytes, 16) == 0);
    assert(mission.received_ms == 12u && mission.lock_frames == 2u);

    detected.sequence = 0;
    assert(head_frame_encode(&detected, bytes));
    assert(accept_stream(&stream, &mission, bytes, sizeof bytes, 20) == 1);
    assert(mission.lock_frames == HEAD_LOCK_FRAMES);
    assert(body_mission_head_current(&mission, 20u + HEAD_LINK_TIMEOUT_MS - 1u));
    assert(!body_mission_head_current(&mission, 20u + HEAD_LINK_TIMEOUT_MS));

    BodyMission stale = mission;
    detected.sample_age_ms = HEAD_MAX_SAMPLE_AGE_MS;
    assert(head_frame_encode(&detected, bytes));
    assert(!body_mission_receive(&stale, bytes, sizeof bytes, 24)); /* Duplicate stale frame. */
    assert(stale.lock_frames == HEAD_LOCK_FRAMES && body_mission_head_current(&stale, 24));
    detected.sequence = 1;
    assert(head_frame_encode(&detected, bytes));
    assert(!body_mission_receive(&stale, bytes, sizeof bytes, 24));
    assert(!stale.recent_frame && stale.lock_frames == 0u && stale.received.sequence == 0u);
    for (uint16_t seq = 2u; seq <= 4u; ++seq) {
        detected.sequence = seq;
        detected.sample_age_ms = 2;
        assert(head_frame_encode(&detected, bytes));
        assert(body_mission_receive(&stale, bytes, sizeof bytes, 24u + 4u * (seq - 1u)));
        assert(stale.lock_frames == seq - 1u);
    }

    detected.sequence = 1;
    detected.session = SESSION + 1u;
    assert(head_frame_encode(&detected, bytes));
    assert(accept_stream(&stream, &mission, bytes, sizeof bytes, 120) == 0);
    detected.session = SESSION;
    detected.sample_age_ms = HEAD_MAX_SAMPLE_AGE_MS;
    assert(head_frame_encode(&detected, bytes));
    assert(accept_stream(&stream, &mission, bytes, sizeof bytes, 121) == 0);
    detected.sample_age_ms = 2;
    assert(head_frame_encode(&detected, bytes));
    assert(accept_stream(&stream, &mission, bytes, sizeof bytes, 122) == 1);
    assert(mission.received_ms == 122u && mission.lock_frames == 1u);

    /* A queued burst at one receive timestamp cannot relock on its own. */
    for (uint16_t seq = 2; seq <= 4; ++seq) {
        detected.sequence = seq;
        assert(head_frame_encode(&detected, bytes));
        assert(accept_stream(&stream, &mission, bytes, sizeof bytes, 122) == 1);
        assert(mission.lock_frames == 1u);
    }
    /* A transparent radio may drain stale data with short inter-frame gaps. */
    for (uint16_t seq = 5; seq <= 9; ++seq) {
        detected.sequence = seq;
        assert(head_frame_encode(&detected, bytes));
        assert(accept_stream(&stream, &mission, bytes, sizeof bytes, 124u + 2u * (seq - 5u)) == 1);
        assert(mission.lock_frames == 1u);
    }
    detected.sequence = 10;
    detected.sample_age_ms = 10;
    assert(head_frame_encode(&detected, bytes));
    assert(accept_stream(&stream, &mission, bytes, sizeof bytes, 136) == 1);
    assert(mission.lock_frames == 1u); /* Its inferred sample time moved backwards. */
    for (uint16_t seq = 11; seq <= 12; ++seq) {
        detected.sequence = seq;
        detected.sample_age_ms = 2;
        assert(head_frame_encode(&detected, bytes));
        assert(accept_stream(&stream, &mission, bytes, sizeof bytes, 136u + 4u * (seq - 10u)) == 1);
        assert(mission.lock_frames == seq - 9u);
    }
    BodyMission timed;
    body_mission_init(&timed, SESSION, 0);
    assert(!body_mission_set_head_transport(&timed, HEAD_MAX_SAMPLE_AGE_MS));
    assert(body_mission_set_head_transport(&timed, 18));
    detected.sequence = 100;
    detected.sample_age_ms = 82;
    assert(head_frame_encode(&detected, bytes));
    assert(!body_mission_receive(&timed, bytes, sizeof bytes, 20));
    assert(!timed.has_sequence && timed.lock_frames == 0);
    detected.sample_age_ms = 73;
    assert(head_frame_encode(&detected, bytes));
    assert(body_mission_receive(&timed, bytes, sizeof bytes, 20));
    assert(body_mission_head_current(&timed, 28));
    assert(!body_mission_head_current(&timed, 29));
    detected.sequence = 101;
    detected.sample_age_ms = 2;
    assert(head_frame_encode(&detected, bytes));
    assert(body_mission_receive(&timed, bytes, sizeof bytes, 29));
    assert(timed.lock_frames == 1);
    assert(!body_mission_set_head_transport(&timed, 0));
    puts("Head stream: corruption, sequence wrap, stale age, disconnect, queued burst and delayed sample");
}

typedef struct {
    uint8_t reg[256];
    uint32_t wait_ms;
    uint32_t reset_delay_ms;
    bool nack;
} FakeImu;

static bool imu_bus_read(void *context, uint8_t address, uint8_t reg, uint8_t *bytes, size_t size)
{
    FakeImu *imu = context;
    assert(address == 0x6a && (size_t)reg + size <= sizeof imu->reg);
    if (imu->nack) {
        return false;
    }
    memcpy(bytes, imu->reg + reg, size);
    return true;
}

static bool imu_bus_write(void *context, uint8_t address, uint8_t reg, uint8_t value)
{
    FakeImu *imu = context;
    assert(address == 0x6a);
    if (imu->nack) {
        return false;
    }
    imu->reg[reg] = value;
    return true;
}

static void imu_bus_delay(void *context, uint32_t delay_ms)
{
    FakeImu *imu = context;
    imu->wait_ms += delay_ms;
    if (imu->wait_ms >= imu->reset_delay_ms && (imu->reg[0x12] & 1u)) {
        imu->reg[0x12] = 0x44;
    }
}

static void check_imu(void)
{
    FakeImu device = {.reg = {[0x0f] = 0x70}, .reset_delay_ms = 3};
    const ImuBus bus = {.context = &device, .read = imu_bus_read,
                        .write = imu_bus_write, .delay_ms = imu_bus_delay};
    assert(imu_configure(&bus));
    assert(device.wait_ms == 3 && device.reg[0x12] == 0x44);
    assert(device.reg[0x10] == 7 && device.reg[0x11] == 7);
    assert(device.reg[0x15] == 2 && device.reg[0x17] == 2);
    ImuSample sample = {.accel_mps2 = {1, 2, 3}};
    device.reg[0x1e] = 2;
    assert(imu_read_sample(&bus, &sample) == IMU_PENDING && sample.accel_mps2[0] == 1.0f);
    device.reg[0x1e] = 3;
    const uint8_t raw[] = {0xe8, 0x03, 0x18, 0xfc, 0x00, 0x80, 0x00, 0x10, 0x00, 0xf0, 0x00, 0x00};
    memcpy(device.reg + 0x22, raw, sizeof raw);
    assert(imu_read_sample(&bus, &sample) == IMU_SAMPLE);
    assert(sample.saturated && fabsf(sample.gyro_rad_s[0] - 0.30543f) < 0.0001f);
    assert(fabsf(sample.gyro_rad_s[1] + 0.30543f) < 0.0001f);
    assert(fabsf(sample.accel_mps2[0] - 9.8014f) < 0.001f);
    assert(fabsf(sample.accel_mps2[1] + 9.8014f) < 0.001f && sample.accel_mps2[2] == 0.0f);
    device.nack = true;
    assert(imu_read_sample(&bus, &sample) == IMU_BUS_ERROR && sample.saturated);
    device.nack = false;
    device.reg[0x0f] = 0x69;
    assert(!imu_configure(&bus));
    device.reg[0x0f] = 0x70;
    device.wait_ms = 0;
    device.reset_delay_ms = 70;
    assert(!imu_configure(&bus) && device.wait_ms == 50);
    puts("IMU: simulated I2C register readback, SI units, not-ready, saturation, wrong ID and timeout");
}

static bool send_range_frame(BodyMission *m, uint32_t now, uint32_t session, uint16_t seq,
                             bool found, int16_t bearing, uint16_t age, uint16_t range_mm)
{
    uint8_t bytes[HEAD_FRAME_SIZE];
    const HeadFrame frame = {
        .session = session, .sequence = seq, .sample_age_ms = age, .detected = found,
        .bearing_cdeg = bearing, .quality = found ? 83 : 0, .range_mm = range_mm
    };
    assert(head_frame_encode(&frame, bytes));
    return body_mission_receive(m, bytes, sizeof bytes, now);
}

static bool send_frame(BodyMission *m, uint32_t now, uint32_t session, uint16_t seq,
                       bool found, int16_t bearing, uint16_t age)
{
    return send_range_frame(m, now, session, seq, found, bearing, age, 0);
}

static BodyInputs healthy_inputs(void)
{
    return (BodyInputs){.drivetrain_healthy = true, .reference_valid = true, .speed_ceiling_mps = 1.0f};
}

static void check_approach_limits(void)
{
    BodyMission mission;
    BodyInputs inputs = healthy_inputs();
    const BodyApproachLimits limits = {.no_range_mps = 0.42f, .crossing_mps = 0.23f, .range_error_m = 0.03f};
    uint32_t now = 0;
    body_mission_init(&mission, SESSION, now);
    assert(!body_mission_set_approach(&mission, &(BodyApproachLimits){.no_range_mps = NAN, .crossing_mps = 0.34f}));
    assert(!body_mission_set_approach(&mission, &(BodyApproachLimits){.no_range_mps = 0.4f, .crossing_mps = 0.2f,
                                                                  .brake_mps2 = -0.1f}));
    assert(!body_mission_set_approach(&mission, &(BodyApproachLimits){.no_range_mps = 0.4f, .crossing_mps = 0.2f,
                                                                  .stop_latency_s = NAN}));
    assert(body_mission_set_approach(&mission, &limits));
    inputs.speed_ceiling_mps = 0.32f;
    assert(!body_mission_tick(&mission, &inputs, now).drive_enabled);
    inputs.start_permitted = true;
    assert(body_mission_tick(&mission, &inputs, now += 5).mode == BODY_WAIT_BEACON);
    assert(!body_mission_set_approach(&mission, &limits));

    BodyCommand command = {0};
    for (uint16_t seq = 1; seq <= 100; ++seq) {
        now += 5;
        assert(send_frame(&mission, now, SESSION, seq, true, 0, 0));
        command = body_mission_tick(&mission, &inputs, now);
    }
    assert(command.drive_enabled && command.speed_mps == inputs.speed_ceiling_mps);
    assert(!command.ranged_approach && command.approach_cap_mps == limits.no_range_mps);

    inputs.range_motion_margin_m = 0.045f;
    now += 5;
    assert(send_range_frame(&mission, now, SESSION, 101, true, 0, 0, 250));
    command = body_mission_tick(&mission, &inputs, now);
    assert(command.ranged_approach && fabsf(command.speed_mps - limits.crossing_mps) < 0.00001f);
    now += 5;
    assert(send_frame(&mission, now, SESSION, 102, true, 0, 0));
    command = body_mission_tick(&mission, &inputs, now);
    assert(!command.ranged_approach && fabsf(command.speed_mps - limits.crossing_mps) < 0.00001f);
    now += 5;
    assert(send_range_frame(&mission, now, SESSION, 103, true, 0, 0, 500));
    command = body_mission_tick(&mission, &inputs, now);
    assert(command.ranged_approach && command.speed_mps > limits.crossing_mps);

    inputs.range_closing_speed_bound_mps = 1.2f;
    const float far_cap = command.approach_cap_mps;
    float previous_cap = far_cap;
    for (uint16_t seq = 104; seq <= 154; ++seq) {
        now += 5;
        assert(send_frame(&mission, now, SESSION, seq, true, 0, 0));
        command = body_mission_tick(&mission, &inputs, now);
        assert(!command.ranged_approach && command.approach_cap_mps <= previous_cap);
        previous_cap = command.approach_cap_mps;
        if (seq == 132u) assert(command.approach_cap_mps < far_cap && command.approach_cap_mps > limits.crossing_mps);
    }
    assert(command.drive_enabled && command.approach_cap_mps == limits.crossing_mps);
    now += 5;
    assert(send_range_frame(&mission, now, SESSION, 155, true, 0, 0, 500));
    command = body_mission_tick(&mission, &inputs, now);
    assert(command.ranged_approach && command.approach_cap_mps == far_cap);
    now += 5;
    assert(send_frame(&mission, now, SESSION, 156, true, 0, 0));
    inputs.range_closing_speed_bound_mps = 0.0f;
    command = body_mission_tick(&mission, &inputs, now);
    assert(command.drive_enabled && command.approach_cap_mps == limits.crossing_mps);

    now += 5;
    assert(send_range_frame(&mission, now, SESSION, 157, true, 0, 0, 500));
    inputs.range_motion_margin_m = NAN;
    assert(body_mission_tick(&mission, &inputs, now += 5).mode == BODY_HOLD);
    inputs.range_motion_margin_m = 0.0f;
    inputs.local_range_valid = true;
    inputs.local_range_lower_m = 2.0f;
    inputs.speed_ceiling_mps = 0.8f;
    for (uint16_t seq = 158; seq <= 274; ++seq) {
        now += 5;
        assert(send_frame(&mission, now, SESSION, seq, true, 0, 0));
        command = body_mission_tick(&mission, &inputs, now);
    }
    assert(command.local_range_approach && command.approach_cap_mps == limits.no_range_mps);
    inputs.local_range_lower_m = 0.14f;
    command = body_mission_tick(&mission, &inputs, now += 5);
    assert(command.local_range_approach && fabsf(command.speed_mps - limits.crossing_mps) < 0.00001f);
    inputs.local_range_valid = false;
    command = body_mission_tick(&mission, &inputs, now += 5);
    assert(!command.local_range_approach && fabsf(command.speed_mps - limits.crossing_mps) < 0.00001f);
    /* A new bearing lock must start with the unranged cap rather than the
     * previous lamp's crossing cap, even if loss and relock arrive together. */
    for (uint16_t seq = 275u; seq <= 320u; ++seq) {
        now += 5u;
        assert(send_frame(&mission, now, SESSION, seq, true, 0, 0));
        command = body_mission_tick(&mission, &inputs, now);
    }
    assert(command.speed_mps > 0.15f && command.approach_cap_mps == limits.crossing_mps);
    assert(send_frame(&mission, now + 1u, SESSION, 321u, false, 0, 0));
    assert(send_frame(&mission, now + 4u, SESSION, 322u, true, 0, 0));
    assert(send_frame(&mission, now + 7u, SESSION, 323u, true, 0, 0));
    assert(send_frame(&mission, now + 10u, SESSION, 324u, true, 0, 0));
    now += 10u;
    command = body_mission_tick(&mission, &inputs, now);
    assert(command.mode == BODY_APPROACH && command.approach_cap_mps == limits.no_range_mps);
    assert(fabsf(command.speed_mps - mission.approach.accel_mps2 * 0.010f) < 0.00001f);
    assert(mission.last_ranged_cap_mps == 0.0f);
    inputs.speed_ceiling_mps = 0.30f;
    for (uint16_t seq = 325u; seq <= 410u; ++seq) {
        now += 5u;
        assert(send_frame(&mission, now, SESSION, seq, true, 0, 0));
        command = body_mission_tick(&mission, &inputs, now);
        assert(command.speed_mps <= inputs.speed_ceiling_mps);
    }
    assert(command.speed_mps == inputs.speed_ceiling_mps && command.speed_mps > limits.crossing_mps);
    inputs.stop_requested = true;
    assert(body_mission_tick(&mission, &inputs, now += 5).mode == BODY_STOPPED);

    body_mission_init(&mission, SESSION, 0);
    assert(body_mission_set_approach(&mission, &limits));
    inputs = healthy_inputs();
    assert(body_mission_tick(&mission, &inputs, 0).mode == BODY_WAIT_START);
    inputs.start_permitted = true;
    assert(body_mission_tick(&mission, &inputs, 5).mode == BODY_WAIT_BEACON);
    now = 5;
    for (uint16_t seq = 1; seq <= HEAD_LOCK_FRAMES; ++seq) {
        now += 5;
        assert(send_range_frame(&mission, now, SESSION, seq, true, 6000, 0, 170));
        command = body_mission_tick(&mission, &inputs, now);
    }
    assert(command.mode == BODY_ALIGN && command.speed_mps == 0.0f);
    inputs.head_sample_to_body_now_rad = -1.0f;
    assert(send_frame(&mission, now += 5, SESSION, HEAD_LOCK_FRAMES + 1, true, 6000, 0));
    command = body_mission_tick(&mission, &inputs, now);
    assert(command.mode == BODY_APPROACH && !command.ranged_approach);
    assert(command.approach_cap_mps == limits.crossing_mps);
    assert(send_frame(&mission, now += 5, SESSION, HEAD_LOCK_FRAMES + 2, false, 0, 0));
    assert(!body_mission_tick(&mission, &inputs, now).drive_enabled);
    for (uint16_t seq = 1; seq <= HEAD_LOCK_FRAMES; ++seq) {
        now += 5;
        assert(send_frame(&mission, now, SESSION, HEAD_LOCK_FRAMES + 2 + seq, true, 6000, 0));
        command = body_mission_tick(&mission, &inputs, now);
    }
    assert(command.mode == BODY_APPROACH && command.approach_cap_mps == limits.no_range_mps);
    puts("Approach: measured range, expiring same-lock bound, fresh-range recovery, relock and stop");
}

static void check_validated_crossing_cap(void)
{
    BodyMission mission;
    BodyInputs inputs = healthy_inputs();
    const BodyApproachLimits limits = {.no_range_mps = 0.42f, .crossing_mps = 0.20f,
                                      .limit_unranged_to_crossing = true};
    body_mission_init(&mission, SESSION, 0u);
    assert(body_mission_set_approach(&mission, &limits));
    assert(body_mission_tick(&mission, &inputs, 0u).mode == BODY_WAIT_START);
    inputs.start_permitted = true;
    assert(body_mission_tick(&mission, &inputs, 5u).mode == BODY_WAIT_BEACON);
    BodyCommand command = {0};
    uint32_t now = 5u;
    for (uint16_t seq = 1u; seq <= 100u; ++seq) {
        now += 5u;
        assert(send_frame(&mission, now, SESSION, seq, true, 0, 0));
        command = body_mission_tick(&mission, &inputs, now);
        assert(command.speed_mps <= limits.crossing_mps);
    }
    assert(command.speed_mps == limits.crossing_mps);
    now += 5u;
    assert(send_range_frame(&mission, now, SESSION, 101u, true, 0, 0, 600));
    command = body_mission_tick(&mission, &inputs, now);
    assert(command.ranged_approach && command.speed_mps > limits.crossing_mps);
    now += 5u;
    assert(send_frame(&mission, now, SESSION, 102u, true, 0, 0));
    inputs.range_closing_speed_bound_mps = 1.0f;
    command = body_mission_tick(&mission, &inputs, now);
    assert(!command.ranged_approach && command.speed_mps == limits.crossing_mps);
    inputs.speed_ceiling_mps = 0.12f;
    command = body_mission_tick(&mission, &inputs, now + 5u);
    assert(command.speed_mps == inputs.speed_ceiling_mps);
    puts("Crossing profile: bearing-only and lost range respect the crossing cap; a fresh distance permits approach speed");
}

static void check_approach_accel_calibration(void)
{
    BodyMission mission;
    BodyInputs inputs = healthy_inputs();
    body_mission_init(&mission, SESSION, 0);
    BodyApproachLimits profile = {.no_range_mps = 0.42f, .crossing_mps = 0.23f, .accel_mps2 = -0.25f};
    assert(!body_mission_set_approach(&mission, &profile));
    profile.accel_mps2 = 0.25f;
    assert(body_mission_set_approach(&mission, &profile));
    assert(body_mission_tick(&mission, &inputs, 0).mode == BODY_WAIT_START);
    inputs.start_permitted = true;
    assert(body_mission_tick(&mission, &inputs, 5).mode == BODY_WAIT_BEACON);
    uint32_t now = 5;
    float previous = 0.0f;
    for (uint16_t seq = 1; seq <= 14; ++seq) {
        const uint32_t step = seq % 2u == 0 ? 10u : 5u;
        now += step;
        assert(send_frame(&mission, now, SESSION, seq, true, 0, 0));
        const BodyCommand cmd = body_mission_tick(&mission, &inputs, now);
        if (seq >= HEAD_LOCK_FRAMES) {
            assert(cmd.drive_enabled);
            assert(fabsf(cmd.speed_mps - previous - profile.accel_mps2 * (float)step / 1000.0f) < 1e-7f);
            previous = cmd.speed_mps;
        }
    }
    inputs.speed_ceiling_mps = previous * 0.5f;
    assert(body_mission_tick(&mission, &inputs, now + 5u).speed_mps == inputs.speed_ceiling_mps);
    puts("Approach ramp: measured acceleration scales by elapsed time and yields immediately to a lower cap");
}

static void check_bearing_range(void)
{
    const BearingRangeConfig config = {.enabled = true, .optical_error_rad = 0.02f,
        .min_baseline_m = 0.12f, .parallax_margin_rad = 0.08f, .max_span_m = 0.32f, .window_ms = 900u};
    assert(bearing_range_config_valid(&config));
    BearingRange tracker = {0};
    const float x[] = {1.0f, 1.5f, 2.0f};
    const float y[] = {2.0f, 2.15f, 2.45f};
    BearingRay ray = {0};
    for (unsigned i = 0; i < 3; ++i) {
        const float direction = atan2f(2.0f - y[i], 2.4f - x[i]);
        ray = (BearingRay){.x_m = x[i] + 0.004f, .y_m = y[i], .angle_rad = direction + 0.01f,
            .position_error_m = 0.02f, .angle_error_rad = 0.03f,
            .time_ms = UINT32_MAX - 250u + 200u * i};
        const BeaconRangeBounds bound = bearing_range_observe(&tracker, &config, &ray, 5.0f, 6.0f);
        assert(bound.valid == (i == 2));
        if (bound.valid) {
            const float distance = hypotf(2.4f - x[i], 2.0f - y[i]);
            assert(bound.lower_m <= distance && bound.upper_m >= distance);
            assert(bound.upper_m - bound.lower_m <= config.max_span_m);
        }
    }
    ray.time_ms += 5u;
    ray.angle_rad = 1.6f;
    assert(!bearing_range_observe(&tracker, &config, &ray, 5.0f, 6.0f).valid);
    assert(tracker.count == 1u); /* A conflicting new direction invalidates the old target. */
    ray.time_ms += config.window_ms + 1u;
    assert(!bearing_range_observe(&tracker, &config, &ray, 5.0f, 6.0f).valid && tracker.count == 1u);

    tracker.count = 0;
    for (unsigned i = 0; i < 4; ++i) {
        ray.x_m = x[i % 3];
        ray.y_m = 2.0f;
        ray.angle_rad = 0.0f;
        ray.time_ms += 100u;
        assert(!bearing_range_observe(&tracker, &config, &ray, 5.0f, 6.0f).valid);
    }
    assert(tracker.count == 3u);
    ray.angle_rad = NAN;
    assert(!bearing_range_observe(&tracker, &config, &ray, 5.0f, 6.0f).valid && tracker.count == 0u);
    puts("Bearing range: conservative interval, parallax rejection, conflicting ray, expiry and clock wrap");
}

static void check_mission_failures(void)
{
    BodyMission mission;
    BodyInputs inputs = healthy_inputs();
    uint32_t t = UINT32_MAX - 40u;
    body_mission_init(&mission, SESSION, t);
    inputs.start_permitted = true;
    assert(!body_mission_tick(&mission, &inputs, t).drive_enabled);
    assert(mission.mode == BODY_WAIT_START);
    inputs.start_permitted = false;
    assert(!body_mission_tick(&mission, &inputs, t += 5).drive_enabled);
    assert(send_frame(&mission, t, SESSION, 65533, true, 0, 0));
    inputs.start_permitted = true;
    assert(body_mission_tick(&mission, &inputs, t += 5).mode == BODY_WAIT_BEACON);
    assert(!send_frame(&mission, t, SESSION + 1, 65534, true, 0, 0));
    assert(!send_frame(&mission, t, SESSION, 65534, true, 0, 100));
    assert(send_frame(&mission, t, SESSION, 65534, true, 17900, 15));
    assert(!send_frame(&mission, t, SESSION, 65534, true, 0, 0));
    assert(!send_frame(&mission, t, SESSION, 65533, true, 0, 0));
    assert(!body_mission_tick(&mission, &inputs, t += 5).drive_enabled);
    assert(send_frame(&mission, t, SESSION, 65535, true, -17900, 15));
    assert(!body_mission_tick(&mission, &inputs, t += 5).drive_enabled);
    assert(send_frame(&mission, t, SESSION, 0, true, 17900, 15));
    BodyCommand command = body_mission_tick(&mission, &inputs, t += 5);
    assert(command.mode == BODY_ALIGN && command.speed_mps == 0.0f && command.yaw_rate_rad_s > 0.0f);
    inputs.head_sample_to_body_now_rad = (float)-PI;
    assert(body_mission_tick(&mission, &inputs, t += 5).mode == BODY_APPROACH);
    assert(send_frame(&mission, t, SESSION, 2, true, 17900, 0));
    assert(body_mission_tick(&mission, &inputs, t += 5).mode == BODY_APPROACH);
    assert(send_frame(&mission, t, SESSION, 5, true, 17900, 0));
    assert(body_mission_tick(&mission, &inputs, t += 5).mode == BODY_HOLD);
    assert(send_frame(&mission, t, SESSION, 6, true, 17900, 0));
    assert(body_mission_tick(&mission, &inputs, t += 5).mode == BODY_HOLD);
    assert(send_frame(&mission, t, SESSION, 8, true, 17900, 0));
    assert(body_mission_tick(&mission, &inputs, t += 5).mode == BODY_HOLD);
    assert(send_frame(&mission, t, SESSION, 9, true, 17900, 0));
    assert(body_mission_tick(&mission, &inputs, t += 5).mode == BODY_HOLD);
    assert(send_frame(&mission, t, SESSION, 10, true, 17900, 0));
    assert(body_mission_tick(&mission, &inputs, t += 5).mode == BODY_APPROACH);
    assert(send_frame(&mission, t, SESSION, 12, true, 17900, 0));
    assert(body_mission_tick(&mission, &inputs, t += 5).mode == BODY_APPROACH);
    assert(send_frame(&mission, t, SESSION, 14, true, 17900, 0));
    assert(body_mission_tick(&mission, &inputs, t += 5).mode == BODY_HOLD);
    inputs.reference_valid = false;
    assert(!body_mission_tick(&mission, &inputs, t += 5).drive_enabled);
    inputs.reference_valid = true;
    for (unsigned i = 0; i < 16; ++i) {
        command = body_mission_tick(&mission, &inputs, t += 5);
    }
    assert(command.mode == BODY_HOLD && !command.drive_enabled && command.speed_mps == 0.0f);
    assert(!send_frame(&mission, t, SESSION, 14, true, 0, 0));
    assert(send_frame(&mission, t, SESSION, 15, false, 0, 0));
    assert(body_mission_tick(&mission, &inputs, t += 5).mode == BODY_HOLD);
    inputs.stop_requested = true;
    assert(body_mission_tick(&mission, &inputs, t += 5).mode == BODY_STOPPED);
    inputs.stop_requested = false;
    assert(body_mission_tick(&mission, &inputs, t += 5).mode == BODY_STOPPED);

    body_mission_init(&mission, SESSION, t);
    inputs.start_permitted = false;
    assert(body_mission_tick(&mission, &inputs, t).mode == BODY_WAIT_START);
    inputs.start_permitted = true;
    assert(body_mission_tick(&mission, &inputs, t += 36).mode == BODY_FAULT);
    assert(body_mission_tick(&mission, &inputs, t += 5).mode == BODY_FAULT);
    puts("Mission: first light, wraparound, single packet loss, contiguous reacquisition, stop and missed deadline");
}

static void check_capture_recovery(void)
{
    for (unsigned loss_delivered = 0; loss_delivered < 2u; ++loss_delivered) {
        BodyMission mission;
        BodyInputs inputs = healthy_inputs();
        uint32_t now = 0u;
        HeadCaptureRecovery recovery = {.sequence = UINT16_MAX - 5u};
        body_mission_init(&mission, SESSION, now);
        assert(body_mission_tick(&mission, &inputs, now).mode == BODY_WAIT_START);
        inputs.start_permitted = true;
        assert(body_mission_tick(&mission, &inputs, now += 5u).mode == BODY_WAIT_BEACON);
        for (unsigned i = 0; i < HEAD_LOCK_FRAMES; ++i) {
            head_capture_note_window(&recovery);
            assert(send_frame(&mission, now += 5u, SESSION, recovery.sequence, true, 0, 2));
            assert(body_mission_tick(&mission, &inputs, now).drive_enabled == (i + 1u == HEAD_LOCK_FRAMES));
        }
        assert(recovery.sequence == UINT16_MAX - 2u);
        assert(head_capture_note_loss(&recovery));
        assert(recovery.sequence == 0u);
        if (loss_delivered != 0u) {
            BeaconObservation absent = {0};
            uint8_t bytes[HEAD_FRAME_SIZE];
            assert(observation_encode(&absent, SESSION, recovery.sequence, 0u, bytes));
            assert(body_mission_receive(&mission, bytes, sizeof bytes, now += 5u));
            assert(body_mission_tick(&mission, &inputs, now).mode == BODY_HOLD);
        }
        for (unsigned i = 0; i < HEAD_LOCK_FRAMES; ++i) {
            head_capture_note_window(&recovery);
            assert(send_frame(&mission, now += 5u, SESSION, recovery.sequence, true, 0, 2));
            const BodyCommand command = body_mission_tick(&mission, &inputs, now);
            assert(command.mode == (i + 1u == HEAD_LOCK_FRAMES ? BODY_APPROACH : BODY_HOLD));
            assert(command.drive_enabled == (i + 1u == HEAD_LOCK_FRAMES));
        }
        assert(!head_capture_note_loss(&recovery));
    }
    HeadCaptureRecovery recovery = {0};
    assert(head_capture_note_loss(&recovery));
    for (unsigned i = 1; i < BEACON_SAMPLE_HZ / BEACON_SAMPLES; ++i) {
        head_capture_note_window(&recovery);
    }
    assert(!head_capture_note_loss(&recovery));
    head_capture_note_window(&recovery);
    assert(head_capture_note_loss(&recovery));
    for (unsigned prefix = 0; prefix < HEAD_FRAME_SIZE; ++prefix) {
        BodyMission mission;
        HeadByteStream stream = {0};
        uint8_t prior[HEAD_FRAME_SIZE], loss[HEAD_FRAME_SIZE];
        const BeaconObservation found = {.bearing_rad = 0.33f, .directionality = 0.91f, .detected = true};
        const BeaconObservation absent = {0};
        body_mission_init(&mission, SESSION, 0u);
        assert(observation_encode(&found, SESSION, 0x1011u, 2u, prior));
        assert(observation_encode(&absent, SESSION, 0x1014u, 0u, loss));
        assert(accept_stream(&stream, &mission, prior, prefix, 5u) == 0u);
        assert(accept_stream(&stream, &mission, loss, sizeof loss, 6u) == 1u);
        assert(!mission.received.detected && mission.received.sequence == 0x1014u);
    }
    puts("Head capture recovery: loss frame, dropped loss frame, sequence wrap, three fresh frames and bounded retry");
}

static void check_head_reboot_quiet(void)
{
    BodyMission mission;
    BodyInputs inputs = healthy_inputs();
    uint32_t now = 0;
    body_mission_init(&mission, SESSION, now);
    assert(body_mission_set_head_transport(&mission, 15u));
    assert(body_mission_tick(&mission, &inputs, now).mode == BODY_WAIT_START);
    inputs.start_permitted = true;
    assert(body_mission_tick(&mission, &inputs, now += 5u).mode == BODY_WAIT_BEACON);
    for (unsigned i = 0; i < HEAD_LOCK_FRAMES; ++i) {
        assert(send_frame(&mission, now += 5u, SESSION, (uint16_t)(65533u + i), true, 0, 2u));
        assert(body_mission_tick(&mission, &inputs, now).drive_enabled == (i + 1u == HEAD_LOCK_FRAMES));
    }

    /* A quick restart at the sequence wrap is otherwise indistinguishable
     * from one missing frame and can inherit the previous lock. */
    BodyMission quick_restart = mission;
    assert(send_frame(&quick_restart, now + 35u, SESSION, 1u, true, 0, 2u));
    assert(quick_restart.lock_frames == HEAD_LOCK_FRAMES);

    const uint32_t restarted_at = now + HEAD_BOOT_QUIET_MS;
    const uint32_t last_rx = now;
    for (; now < restarted_at; now += 5u) {
        const BodyCommand command = body_mission_tick(&mission, &inputs, now);
        assert(command.drive_enabled == (now - last_rx < HEAD_LINK_TIMEOUT_MS));
    }
    for (uint16_t seq = 1; seq <= HEAD_LOCK_FRAMES; ++seq, now += 5u) {
        assert(send_frame(&mission, now, SESSION, seq, true, 0, 2u));
        assert(body_mission_tick(&mission, &inputs, now).drive_enabled == (seq == HEAD_LOCK_FRAMES));
        assert(mission.lock_frames == seq);
    }

    /* A restart from a non-wrapped sequence is rejected in the old session.
     * Re-preparation clears that anchor with the drive disabled. */
    assert(send_frame(&mission, now, SESSION, 4000u, true, 0, 2u));
    const uint32_t previous_rx = now;
    for (; now - previous_rx <= HEAD_BOOT_QUIET_MS; now += 5u) {
        if (now - previous_rx >= HEAD_BOOT_QUIET_MS) {
            assert(!send_frame(&mission, now, SESSION, 1u, true, 0, 2u));
        }
        assert(!body_mission_tick(&mission, &inputs, now).drive_enabled);
    }
    assert(mission.received.sequence == 4000u && !mission.recent_frame);
    now += HEAD_LINK_TIMEOUT_MS;
    body_mission_init(&mission, SESSION + 1u, now);
    assert(!send_frame(&mission, now, SESSION, 1u, true, 0, 2u));
    assert(send_frame(&mission, now, SESSION + 1u, 1u, true, 0, 2u));
    puts("Head reboot: sequence wrap cannot inherit an old lock after boot silence; new session clears the old sequence");
}

static void check_alignment_after_optical_loss(void)
{
    const int16_t angles_cdeg[] = {3850, 4120, 3880, 4010, 3600, 3390, 3880};
    const BodyMode modes[] = {BODY_APPROACH, BODY_ALIGN, BODY_ALIGN, BODY_ALIGN, BODY_ALIGN,
                              BODY_APPROACH, BODY_APPROACH};
    for (int sign = -1; sign <= 1; sign += 2) {
        uint32_t now = 0;
        uint16_t sequence = 0;
        BodyMission mission;
        BodyInputs inputs = healthy_inputs();
        body_mission_init(&mission, SESSION, now);
        assert(body_mission_tick(&mission, &inputs, now).mode == BODY_WAIT_START);
        inputs.start_permitted = true;
        assert(body_mission_tick(&mission, &inputs, now += 5).mode == BODY_WAIT_BEACON);
        for (unsigned i = 0; i < HEAD_LOCK_FRAMES; ++i) {
            assert(send_frame(&mission, now += 5, SESSION, ++sequence, true, (int16_t)(sign * 3850), 3));
            const BodyCommand command = body_mission_tick(&mission, &inputs, now);
            assert(command.drive_enabled == (i + 1 == HEAD_LOCK_FRAMES));
        }
        for (unsigned i = 0; i < sizeof modes / sizeof modes[0]; ++i) {
            assert(send_frame(&mission, now += 5, SESSION, ++sequence, true, (int16_t)(sign * angles_cdeg[i]), 3));
            const BodyCommand command = body_mission_tick(&mission, &inputs, now);
            assert(command.mode == modes[i] && command.drive_enabled);
            assert(command.yaw_rate_rad_s * (float)sign > 0.0f);
            assert((command.speed_mps > 0.0f) == (command.mode == BODY_APPROACH));
        }
        assert(send_frame(&mission, now += 5, SESSION, ++sequence, false, 0, 3));
        const BodyCommand lost = body_mission_tick(&mission, &inputs, now);
        assert(lost.mode == BODY_HOLD && !lost.drive_enabled && lost.speed_mps == 0.0f);
        for (unsigned i = 0; i < HEAD_LOCK_FRAMES; ++i) {
            assert(send_frame(&mission, now += 5, SESSION, ++sequence, true, (int16_t)(sign * 3300), 3));
            const BodyCommand command = body_mission_tick(&mission, &inputs, now);
            assert(command.mode == (i + 1 == HEAD_LOCK_FRAMES ? BODY_APPROACH : BODY_HOLD));
            assert(command.speed_mps <= BODY_ACCEL_MPS2 * 0.005f + 0.00001f);
        }
    }
    puts("Mission alignment: no forward chatter near the boundary, optical loss stops, three frames restart the ramp");
}

typedef struct {
    bool gate;
    bool heartbeat;
    bool staged;
    bool reject_motion;
    bool reject_neutral;
    unsigned edges;
    float speed;
    float yaw;
} TestDrive;

static void set_gate_request(void *context, bool enabled)
{
    TestDrive *drive = context;
    if (enabled) {
        assert(drive->staged);
    }
    drive->gate = enabled;
    drive->staged = false;
}

static bool set_motion(void *context, float speed, float yaw)
{
    TestDrive *drive = context;
    if (speed == 0.0f && yaw == 0.0f) {
        assert(!drive->gate);
        if (drive->reject_neutral) {
            return false;
        }
    } else if (drive->reject_motion) {
        return false;
    }
    drive->staged = true;
    drive->speed = speed;
    drive->yaw = yaw;
    return true;
}

static void set_heartbeat(void *context, bool level)
{
    TestDrive *drive = context;
    if (drive->heartbeat != level) {
        ++drive->edges;
    }
    drive->heartbeat = level;
}

static DriveOutputs test_outputs(TestDrive *drive)
{
    return (DriveOutputs){drive, set_gate_request, set_motion, set_heartbeat};
}

static void qualify_and_drive(DriveControl *control, BodyInputs *inputs, uint32_t *now)
{
    inputs->start_permitted = false;
    for (uint32_t i = 0; i <= START_STABLE_MS; i += 5) {
        assert(drive_control_tick(control, inputs, *now += 5).mode == BODY_WAIT_START);
    }
    inputs->start_permitted = true;
    for (uint32_t i = 0; i < START_STABLE_MS; i += 5) {
        assert(drive_control_tick(control, inputs, *now += 5).mode == BODY_WAIT_START);
    }
    assert(drive_control_tick(control, inputs, *now += 5).mode == BODY_WAIT_BEACON);
    assert(!drive_control_tick(control, inputs, *now += 5).drive_enabled);

    for (uint16_t seq = 1; seq <= HEAD_LOCK_FRAMES; ++seq) {
        *now += 5;
        assert(send_frame(&control->mission, *now, control->mission.session, seq, true, 0, 0));
        const BodyCommand command = drive_control_tick(control, inputs, *now);
        assert(command.drive_enabled == (seq == HEAD_LOCK_FRAMES));
    }
}

static void check_drive_control(void)
{
    TestDrive drive = {.gate = true, .heartbeat = true, .speed = 0.5f};
    const DriveOutputs outputs = test_outputs(&drive);
    DriveControl control;
    BodyInputs inputs = healthy_inputs();
    uint32_t now = UINT32_MAX - 55u;
    drive_control_init(&control, &outputs, SESSION, now);
    assert(!drive.gate && !drive.heartbeat && drive.speed == 0.0f);

    inputs.start_permitted = true;
    for (unsigned i = 0; i < 8; ++i) {
        assert(drive_control_tick(&control, &inputs, now += 5).mode == BODY_WAIT_START);
    }
    inputs.start_permitted = false;
    assert(drive_control_tick(&control, &inputs, now += 5).mode == BODY_WAIT_START);
    inputs.start_permitted = true;
    for (unsigned i = 0; i < 8; ++i) {
        assert(drive_control_tick(&control, &inputs, now += 5).mode == BODY_WAIT_START);
        assert(!drive.gate);
    }
    qualify_and_drive(&control, &inputs, &now);
    assert(drive.gate && drive.speed > 0.0f);
    const unsigned edges_at_now = drive.edges;
    assert(drive_control_tick(&control, &inputs, now).drive_enabled);
    assert(drive.edges == edges_at_now);
    for (unsigned i = 0; i < 16; ++i) {
        (void)drive_control_tick(&control, &inputs, now += 5);
    }
    assert(!drive.gate && drive.speed == 0.0f && control.mission.mode == BODY_HOLD);
    for (uint16_t seq = 4; seq <= 6; ++seq) {
        now += 5;
        assert(send_frame(&control.mission, now, SESSION, seq, true, 0, 0));
        assert(drive_control_tick(&control, &inputs, now).drive_enabled == (seq == 6));
    }
    inputs.start_permitted = false;
    assert(drive_control_tick(&control, &inputs, now += 5).mode == BODY_STOPPED);
    assert(!drive.gate && drive.speed == 0.0f);
    const unsigned edges_after_stop = drive.edges;
    inputs.start_permitted = true;
    assert(drive_control_tick(&control, &inputs, now += 5).mode == BODY_STOPPED);
    assert(drive.edges == edges_after_stop);

    for (unsigned scenario = 0; scenario < 4; ++scenario) {
        drive_control_init(&control, &outputs, SESSION + scenario + 1u, now);
        inputs = healthy_inputs();
        qualify_and_drive(&control, &inputs, &now);
        assert(drive.gate);
        inputs.stop_requested = scenario == 0;
        inputs.drivetrain_healthy = scenario != 1;
        const unsigned last_edges = drive.edges;
        const BodyMode terminal = inputs.stop_requested ? BODY_STOPPED : BODY_FAULT;
        drive.reject_motion = scenario == 3;
        assert(drive_control_tick(&control, &inputs, now += scenario == 2 ? 36u : 5u).mode == terminal);
        assert(!drive.gate && drive.speed == 0.0f && drive.yaw == 0.0f);
        assert(drive.edges == last_edges);
        drive.reject_motion = false;
        inputs = healthy_inputs();
        inputs.start_permitted = true;
        assert(drive_control_tick(&control, &inputs, now += 5).mode == terminal);
        assert(!drive.gate && drive.edges == last_edges);
    }

    /* A reboot with an uncleared previous PWM cannot accept a new start. */
    drive.reject_neutral = true;
    drive_control_init(&control, &outputs, SESSION + 5u, now);
    assert(!drive.gate && control.mission.mode == BODY_FAULT);
    drive.reject_neutral = false;
    assert(drive_control_tick(&control, &inputs, now += 5).mode == BODY_FAULT);

    drive_control_init(&control, &outputs, SESSION + 6u, now);
    inputs = healthy_inputs();
    qualify_and_drive(&control, &inputs, &now);
    drive.reject_neutral = true;
    inputs.reference_valid = false;
    assert(drive_control_tick(&control, &inputs, now += 5).mode == BODY_FAULT && !drive.gate);
    drive.reject_neutral = false;
    inputs.reference_valid = true;
    for (uint16_t seq = 4; seq <= 6; ++seq) {
        now += 5;
        assert(send_frame(&control.mission, now, SESSION + 6u, seq, true, 0, 0));
        assert(drive_control_tick(&control, &inputs, now).mode == BODY_FAULT && !drive.gate);
    }
    puts("Drive output: startup and short glitches, optical loss and relock, permission withdrawal, stop, "
         "driver fault, deadline, setpoint and neutral rejection");
}

typedef struct {
    WheelDrive control;
    const WheelDriveConfig *config;
    float effort[WHEEL_COUNT];
    double velocity[WHEEL_COUNT];
    double position[WHEEL_COUNT];
    double supply;
    double coast_mps2;
    unsigned off_ticks[WHEEL_COUNT];
    int previous_direction[WHEEL_COUNT];
    bool locked[WHEEL_COUNT];
    bool reject_effort;
    bool gate;
    bool heartbeat;
} WheelPlant;

static const WheelDriveConfig wheel_config = {
    .calibration = {
        {.meters_per_count = 0.00015f, .encoder_polarity = 1,
         .static_effort = 0.09f, .speed_feedforward = 1.10f, .kp = 1.4f, .ki = 8.0f},
        {.meters_per_count = 0.00015f, .encoder_polarity = -1,
         .static_effort = 0.09f, .speed_feedforward = 1.25f, .kp = 1.4f, .ki = 8.0f},
    },
    .forward_scale = 1.0f, .yaw_arm_m = 0.036f, .max_wheel_mps = 0.60f,
    .max_feedback_mps = 1.5f, .max_effort = 0.90f, .wheel_accel_mps2 = 1.6f,
};

static void plant_gate(void *context, bool enabled)
{
    ((WheelPlant *)context)->gate = enabled;
}

static void plant_heartbeat(void *context, bool level)
{
    ((WheelPlant *)context)->heartbeat = level;
}

static bool plant_effort(void *context, float left, float right)
{
    WheelPlant *plant = context;
    if (plant->reject_effort && (left != 0.0f || right != 0.0f)) {
        return false;
    }
    const float effort[WHEEL_COUNT] = {left, right};
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        assert(isfinite(effort[i]) && fabsf(effort[i]) <= plant->config->max_effort);
        const int sign = (effort[i] > 0.0f) - (effort[i] < 0.0f);
        if (sign && plant->previous_direction[i] == -sign) {
            assert(plant->off_ticks[i] * 5u >= WHEEL_REVERSE_DELAY_MS - 5u);
            assert((double)sign * plant->velocity[i] > -0.05);
        }
        if (sign != 0) {
            plant->previous_direction[i] = sign;
            plant->off_ticks[i] = 0;
        }
        plant->effort[i] = effort[i];
    }
    return true;
}

static WheelEncoders plant_step(WheelPlant *plant, uint32_t now_ms)
{
    static const double gain[WHEEL_COUNT] = {0.92, 0.79};
    static const double tau[WHEEL_COUNT] = {0.070, 0.095};
    WheelEncoders sample = {.valid = true, .time_ms = now_ms};
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        const WheelCalibration *c = &plant->config->calibration[i];
        const float effort = plant->gate ? plant->effort[i] : 0.0f;
        const double steady = copysign(fmax(0.0, fabs(effort) - 0.08) * gain[i] * plant->supply, effort);
        if (effort == 0.0f) {
            ++plant->off_ticks[i];
        }
        if (plant->locked[i]) {
            plant->velocity[i] = 0.0;
        } else if (effort == 0.0f && plant->coast_mps2 > 0.0) {
            const double speed = fabs(plant->velocity[i]);
            const double duration = fmin(0.005, speed / plant->coast_mps2);
            const double next_speed = fmax(0.0, speed - plant->coast_mps2 * duration);
            plant->position[i] += copysign((speed + next_speed) * 0.5 * duration, plant->velocity[i]);
            plant->velocity[i] = copysign(next_speed, plant->velocity[i]);
        } else {
            plant->velocity[i] += (steady - plant->velocity[i]) * 0.005 / tau[i];
            plant->position[i] += plant->velocity[i] * 0.005;
        }
        const int64_t displacement_counts = llround(plant->position[i] / c->meters_per_count);
        const uint32_t offset = i == WHEEL_LEFT ? UINT32_MAX - 3u : 3u;
        sample.counts[i] = offset + (uint32_t)(displacement_counts * c->encoder_polarity);
    }
    return sample;
}

static void plant_init(WheelPlant *plant, const WheelDriveConfig *config, uint32_t now_ms, uint32_t session)
{
    *plant = (WheelPlant){.supply = 1.0, .config = config};
    const WheelBoard board = {plant, plant_gate, plant_effort, plant_heartbeat};
    const WheelEncoders baseline = {.valid = true, .time_ms = now_ms, .counts = {UINT32_MAX - 3u, 3u}};
    assert(wheel_drive_init(&plant->control, config, &board, &baseline, session, now_ms));
}

static BodyCommand plant_tick(WheelPlant *plant, BodyInputs *inputs, uint32_t now_ms,
                              uint16_t seq, int16_t bearing)
{
    const WheelEncoders sample = plant_step(plant, now_ms);
    BodyMission *mission = &plant->control.drive.mission;
    assert(send_frame(mission, now_ms, mission->session, seq, true, bearing, 0));
    return wheel_drive_tick(&plant->control, inputs, &sample, now_ms);
}

static void check_fixture_wheel_loop(void)
{
    WheelDriveConfig config = wheel_config;
    config.max_wheel_mps = 0.10f;
    config.max_effort = 0.30f;
    config.wheel_accel_mps2 = 0.40f;
    WheelPlant plant;
    for (unsigned failure = 0; failure < 4; ++failure) {
        const WheelFault faults[] = {WHEEL_FAULT_ENCODER, WHEEL_FAULT_OUTPUT,
                                     WHEEL_FAULT_LEFT_STALL, WHEEL_FAULT_RIGHT_STALL};
        uint32_t now = UINT32_MAX - 100u;
        plant_init(&plant, &config, now, SESSION);
        const WheelEncoders ready = plant_step(&plant, now += 5u);
        assert(wheel_drive_track(&plant.control, &ready, 0.10f, 0.10f, now));
        assert(!plant.gate); /* The physical gate is owned by the fixture. */
        plant_gate(&plant, true);
        for (unsigned i = 0; i < 300; ++i) {
            const WheelEncoders sample = plant_step(&plant, now += 5u);
            assert(wheel_drive_track(&plant.control, &sample, 0.10f, 0.10f, now));
        }
        assert(fabs(plant.velocity[WHEEL_LEFT] - 0.10) < 0.015);
        assert(fabs(plant.velocity[WHEEL_RIGHT] - 0.10) < 0.015);
        plant.reject_effort = failure == 1;
        if (failure >= 2) {
            plant.locked[failure - 2u] = true;
        }
        for (unsigned i = 0; plant.gate && i < 75; ++i) {
            WheelEncoders sample = plant_step(&plant, now += 5u);
            sample.valid = failure != 0;
            (void)wheel_drive_track(&plant.control, &sample, 0.10f, 0.10f, now);
        }
        assert(!plant.gate && plant.control.fault == faults[failure]);
        assert(plant.effort[WHEEL_LEFT] == 0.0f && plant.effort[WHEEL_RIGHT] == 0.0f);
        const WheelEncoders sample = plant_step(&plant, now += 5u);
        assert(!wheel_drive_track(&plant.control, &sample, 0.10f, 0.10f, now) && !plant.gate);
    }
    puts("Wheel fixture: dual 0.10 m/s step, 0.30 effort cap, invalid sample, output rejection, both stall trips");
}

static void check_low_speed_encoder_progress(void)
{
    WheelDriveConfig config = wheel_config;
    const WheelFault faults[] = {WHEEL_FAULT_LEFT_STALL, WHEEL_FAULT_RIGHT_STALL};
    for (unsigned lost = 0; lost < WHEEL_COUNT; ++lost) {
        for (unsigned jitter = 0; jitter <= 1u; ++jitter) {
            WheelPlant plant;
            uint32_t now = UINT32_MAX - 100u;
            config.calibration[WHEEL_LEFT].meters_per_count = jitter ? 0.0002f : 0.002f;
            config.calibration[WHEEL_RIGHT].meters_per_count = config.calibration[WHEEL_LEFT].meters_per_count;
            plant_init(&plant, &config, now, SESSION);
            plant_gate(&plant, true);
            WheelEncoders sample = {.valid = true, .counts = {UINT32_MAX - 3u, 3u}};
            for (unsigned tick = 0; tick < 600; ++tick) {
                sample.time_ms = now += 5u;
                for (unsigned side = 0; side < WHEEL_COUNT; ++side) {
                    const int sign = side == WHEEL_LEFT ? 1 : -1;
                    int step_sign = 0;
                    if (tick < 60u || side != lost) {
                        /* At 0.02 m/s, either one coarse count per 100 ms or
                         * one fine count per 10 ms. */
                        const unsigned count_ticks = jitter ? 2u : 20u;
                        step_sign = (tick + 1u) % count_ticks == 0u;
                    } else if (jitter && (tick + 1u) % 20u == 0u) {
                        step_sign = (tick + 1u) % 40u == 0u ? -1 : 1;
                    }
                    sample.counts[side] += (uint32_t)(step_sign * sign * config.calibration[side].encoder_polarity);
                }
                if (!wheel_drive_track(&plant.control, &sample, 0.02f, -0.02f, now)) {
                    if (jitter) {
                        assert(tick >= 109u && tick <= 131u);
                    } else {
                        assert(tick >= 219u && tick <= 223u);
                    }
                    break;
                }
            }
            assert(plant.control.fault == faults[lost] && !plant.gate);
            assert(plant.effort[WHEEL_LEFT] == 0.0f && plant.effort[WHEEL_RIGHT] == 0.0f);
            sample.time_ms = now += 5u;
            sample.counts[lost] += 1u;
            assert(!wheel_drive_track(&plant.control, &sample, 0.02f, -0.02f, now) && !plant.gate);
        }
    }
    puts("Wheel fixture: sparse valid low-speed counts, stationary/jittering feedback on either side and latched cutoff");
}

static void check_wheel_wrong_direction(void)
{
    const WheelFault expected[] = {WHEEL_FAULT_LEFT_WRONG_DIRECTION, WHEEL_FAULT_RIGHT_WRONG_DIRECTION};
    for (unsigned wrong = 0; wrong <= WHEEL_COUNT; ++wrong) {
        WheelPlant plant;
        uint32_t now = UINT32_MAX - 200u;
        plant_init(&plant, &wheel_config, now, SESSION);
        WheelEncoders sample = {.valid = true, .counts = {UINT32_MAX - 3u, 3u}};
        for (unsigned i = 0; i < 30u; ++i) {
            sample.time_ms = now += 5u;
            assert(wheel_drive_track(&plant.control, &sample, 0.10f, 0.10f, now));
        }
        plant_gate(&plant, true);
        const uint32_t injected_ms = now;
        for (unsigned i = 0; i < 16u && plant.gate; ++i) {
            sample.time_ms = now += 5u;
            for (unsigned wheel = 0; wheel < WHEEL_COUNT; ++wheel) {
                const int polarity = wheel_config.calibration[wheel].encoder_polarity;
                const int step = wrong == wheel || (wrong == WHEEL_COUNT && wheel == WHEEL_LEFT && i < 5u) ? -3 : 3;
                sample.counts[wheel] += (uint32_t)(step * polarity);
            }
            (void)wheel_drive_track(&plant.control, &sample, 0.10f, 0.10f, now);
        }
        if (wrong == WHEEL_COUNT) {
            assert(plant.gate && plant.control.fault == WHEEL_FAULT_NONE);
            continue;
        }
        assert(!plant.gate && plant.control.fault == expected[wrong]);
        assert(now - injected_ms <= 80u);
        assert(plant.effort[WHEEL_LEFT] == 0.0f && plant.effort[WHEEL_RIGHT] == 0.0f);
        sample.time_ms = now += 5u;
        assert(!wheel_drive_track(&plant.control, &sample, 0.10f, 0.10f, now) && !plant.gate);
    }
    puts("Wheel fixture: reversed feedback trips either wheel within 80 ms; a brief rebound does not latch");
}

static void check_wheel_reverse_rebound(void)
{
    for (unsigned side = 0; side < WHEEL_COUNT; ++side) {
        for (int direction = -1; direction <= 1; direction += 2) {
            WheelPlant plant;
            uint32_t now = 0u;
            plant_init(&plant, &wheel_config, now, SESSION);
            plant_gate(&plant, true);
            WheelEncoders sample = {.valid = true, .counts = {UINT32_MAX - 3u, 3u}};
            const float target = (float)direction * 0.10f;
            sample.time_ms = now += 5u;
            assert(wheel_drive_track(&plant.control, &sample, target, target, now));
            assert((float)direction * plant.effort[side] > 0.0f);
            for (unsigned i = 0; i < 8u; ++i) {
                ++plant.off_ticks[WHEEL_LEFT];
                ++plant.off_ticks[WHEEL_RIGHT];
                sample.time_ms = now += 5u;
                assert(wheel_drive_track(&plant.control, &sample, 0.0f, 0.0f, now));
            }
            sample.counts[side] += (uint32_t)(3 * direction * wheel_config.calibration[side].encoder_polarity);
            sample.time_ms = now += 5u;
            assert(wheel_drive_track(&plant.control, &sample, -target, -target, now));
            assert(fabsf(plant.control.wheel[side].speed_mps) < WHEEL_REVERSE_SPEED_MPS);
            assert(plant.effort[WHEEL_LEFT] == 0.0f && plant.effort[WHEEL_RIGHT] == 0.0f);
            sample.time_ms = now += 5u;
            assert(wheel_drive_track(&plant.control, &sample, -target, -target, now));
            assert((float)direction * plant.effort[side] < 0.0f);
        }
    }
    puts("Wheel reversal: fresh encoder rebound blocks both outputs before the filtered speed rises");
}

static void check_wheel_lower_cap(void)
{
    for (int dir = -1; dir <= 1; dir += 2) {
        WheelPlant plant;
        plant_init(&plant, &wheel_config, 0, SESSION);
        plant_gate(&plant, true);
        uint32_t now = 0;
        for (unsigned i = 0; i < 450; ++i) {
            const WheelEncoders sample = plant_step(&plant, now += 5);
            assert(wheel_drive_track(&plant.control, &sample, 0.30f * (float)dir, 0.30f * (float)dir, now));
        }
        /* A small reduction near steady speed can leave positive effort
         * even if the proportional feedback is already negative. */
        for (unsigned i = 0; i < 2; ++i) {
            const WheelEncoders sample = plant_step(&plant, now += 5);
            assert(wheel_drive_track(&plant.control, &sample, 0.23f * (float)dir, 0.23f * (float)dir, now));
            for (unsigned side = 0; side < WHEEL_COUNT; ++side) {
                assert(plant.effort[side] == 0.0f && plant.control.wheel[side].coasting_to_lower_target);
            }
        }
        for (unsigned i = 0; i < 400; ++i) {
            const WheelEncoders sample = plant_step(&plant, now += 5);
            assert(wheel_drive_track(&plant.control, &sample, 0.23f * (float)dir, 0.23f * (float)dir, now));
        }
        for (unsigned side = 0; side < WHEEL_COUNT; ++side) {
            assert(!plant.control.wheel[side].coasting_to_lower_target);
            assert(fabs(plant.velocity[side] - 0.23 * dir) < 0.02);
        }
    }
    puts("Wheel speed cap: positive effort removed after a cap drop until both signed wheel speeds settle");
}

static void check_wheel_paired_coast(void)
{
    for (int dir = -1; dir <= 1; dir += 2) {
        const float sign = (float)dir;
        WheelPlant plant;
        plant_init(&plant, &wheel_config, 0, SESSION);
        plant_gate(&plant, true);
        uint32_t now = 0;
        for (unsigned i = 0; i < 450; ++i) {
            const WheelEncoders sample = plant_step(&plant, now += 5);
            assert(wheel_drive_track(&plant.control, &sample, 0.30f * sign, 0.30f * sign, now));
        }
        /* Briefly load one wheel so its feedback is already below the new target. */
        plant.locked[WHEEL_RIGHT] = true;
        for (unsigned i = 0; i < 6; ++i) {
            const WheelEncoders sample = plant_step(&plant, now += 5);
            assert(wheel_drive_track(&plant.control, &sample, 0.30f * sign, 0.30f * sign, now));
        }
        plant.locked[WHEEL_RIGHT] = false;
        for (unsigned i = 0; i < 2; ++i) {
            const WheelEncoders sample = plant_step(&plant, now += 5);
            assert(wheel_drive_track(&plant.control, &sample, 0.23f * sign, 0.20f * sign, now));
            assert(plant.control.wheel[WHEEL_LEFT].speed_mps * sign > 0.23f);
            assert(plant.control.wheel[WHEEL_RIGHT].speed_mps * sign < 0.20f);
            assert(plant.effort[WHEEL_LEFT] == 0.0f && plant.effort[WHEEL_RIGHT] == 0.0f);
        }
        /* A steering correction raises the right target while the left wheel still coasts. */
        const WheelEncoders sample = plant_step(&plant, now += 5);
        assert(wheel_drive_track(&plant.control, &sample, 0.22f * sign, 0.30f * sign, now));
        assert(plant.effort[WHEEL_LEFT] == 0.0f && plant.effort[WHEEL_RIGHT] * sign > 0.0f);
    }
    puts("Wheel speed cap: paired coast with asymmetric feedback, then immediate differential steering");
}

static void check_wheel_differential_launch(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        WheelPlant plant;
        uint32_t now = 0;
        plant_init(&plant, &wheel_config, now, SESSION);
        plant_gate(&plant, true);
        plant.supply = 0.75;
        const float left_request = 0.09f * (float)sign;
        const float right_request = 0.18f * (float)sign;
        float previous = 0.0f;
        for (unsigned i = 0; i < 80; ++i) {
            const WheelEncoders sample = plant_step(&plant, now += 5u);
            assert(wheel_drive_track(&plant.control, &sample, left_request, right_request, now));
            const float left = plant.control.wheel[WHEEL_LEFT].target_mps;
            const float right = plant.control.wheel[WHEEL_RIGHT].target_mps;
            assert(fabsf(right - 2.0f * left) < 0.00001f);
            assert(fabsf(right - previous) <= wheel_config.wheel_accel_mps2 * 0.005f + 0.00001f);
            previous = right;
        }
        assert(fabsf(previous - right_request) < 0.00001f);
    }
    puts("Wheel launch: differential target ratio preserved at reduced drive gain, in forward and reverse");
}

static void check_wheel_loop(void)
{
    WheelPlant plant;
    BodyInputs inputs = healthy_inputs();
    uint32_t now = UINT32_MAX - 65u;
    uint16_t seq = 0;
    double peak = 0.0;
    plant_init(&plant, &wheel_config, now, SESSION);
    for (unsigned i = 0; i < 300; ++i) {
        inputs.start_permitted = i >= 6;
        const BodyCommand command = plant_tick(&plant, &inputs, now += 5, ++seq, 0);
        assert(command.mode != BODY_FAULT && plant.gate == command.drive_enabled);
        peak = fmax(peak, fmax(plant.velocity[WHEEL_LEFT], plant.velocity[WHEEL_RIGHT]));
    }
    assert(plant.gate && peak <= 0.34);
    const double left_error = fabs(plant.velocity[WHEEL_LEFT] - 0.30);
    const double right_error = fabs(plant.velocity[WHEEL_RIGHT] - 0.30);
    assert(left_error < 0.015 && right_error < 0.015);

    plant.supply = 0.75;
    for (unsigned i = 0; i < 180; ++i) {
        assert(plant_tick(&plant, &inputs, now += 5, ++seq, 0).mode == BODY_APPROACH);
    }
    const double weak_supply_error = fmax(fabs(plant.velocity[WHEEL_LEFT] - 0.30),
                                         fabs(plant.velocity[WHEEL_RIGHT] - 0.30));
    assert(weak_supply_error < 0.025);

    unsigned coast = 0;
    bool reversed = false;
    for (unsigned i = 0; i < 100; ++i) {
        const BodyCommand command = plant_tick(&plant, &inputs, now += 5, ++seq, 9000);
        assert(command.mode != BODY_FAULT);
        if (command.mode == BODY_ALIGN && plant.effort[WHEEL_LEFT] == 0.0f &&
            plant.effort[WHEEL_RIGHT] == 0.0f && !reversed) {
            ++coast;
        }
        if (plant.effort[WHEEL_LEFT] < 0.0f) {
            reversed = true;
        }
    }
    assert(coast >= 6 && reversed && plant.velocity[WHEEL_LEFT] < -0.03 && plant.velocity[WHEEL_RIGHT] > 0.03);
    inputs.stop_requested = true;
    assert(plant_tick(&plant, &inputs, now += 5, ++seq, 0).mode == BODY_STOPPED);
    assert(!plant.gate && plant.effort[WHEEL_LEFT] == 0.0f && plant.effort[WHEEL_RIGHT] == 0.0f);

    uint32_t worst_simulated_stall_ms = 0;
    for (unsigned scenario = 0; scenario < 5; ++scenario) {
        inputs = healthy_inputs();
        plant_init(&plant, &wheel_config, now, SESSION + scenario + 1u);
        for (unsigned i = 0; i < 250; ++i) {
            inputs.start_permitted = i >= 6;
            assert(plant_tick(&plant, &inputs, now += 5, ++seq, 0).mode != BODY_FAULT);
        }
        assert(plant.gate);
        if (scenario < WHEEL_COUNT) {
            plant.locked[scenario] = true;
            const uint32_t jam_time = now;
            for (unsigned i = 0; i < 170 && plant.gate; ++i) {
                (void)plant_tick(&plant, &inputs, now += 5, ++seq, 0);
            }
            const WheelFault expected = scenario == WHEEL_LEFT ? WHEEL_FAULT_LEFT_STALL : WHEEL_FAULT_RIGHT_STALL;
            assert(plant.control.fault == expected);
            if (now - jam_time > worst_simulated_stall_ms) {
                worst_simulated_stall_ms = now - jam_time;
            }
        } else if (scenario == 4) {
            plant.reject_effort = true;
            assert(plant_tick(&plant, &inputs, now += 5, ++seq, 0).mode == BODY_FAULT);
            assert(plant.control.fault == WHEEL_FAULT_OUTPUT);
        } else {
            WheelEncoders sample = plant_step(&plant, now += 5);
            if (scenario == 2) {
                sample.time_ms -= 11;
            } else {
                sample.counts[WHEEL_RIGHT] += 3000;
            }
            assert(wheel_drive_tick(&plant.control, &inputs, &sample, now).mode == BODY_FAULT);
            assert(plant.control.fault == WHEEL_FAULT_ENCODER);
        }
        assert(!plant.gate && plant.effort[WHEEL_LEFT] == 0.0f && plant.effort[WHEEL_RIGHT] == 0.0f);
        assert(plant_tick(&plant, &inputs, now += 5, ++seq, 0).mode == BODY_FAULT);
    }
    assert(worst_simulated_stall_ms <= 400);
    printf("Wheel loop: asymmetric response, count wrap, 25%% effort gain drop, %u ms reverse coast, "
           "both stall directions <= %lu ms, stale / jump / stage rejection cutoff. "
           "Peak %.3f m/s; final errors %.3f/%.3f, disturbance %.3f m/s\n",
           coast * 5u, (unsigned long)worst_simulated_stall_ms,
           peak, left_error, right_error, weak_supply_error);
}

typedef struct { double x; double y; } Point;

static const FieldLimit field_limit = {
    .width_m = 5.5f, .length_m = 6.5f, .footprint_m = 0.12f, .position_margin_m = 0.08f,
    .stop_latency_s = 0.12f, .brake_mps2 = 0.70f, .max_speed_mps = 0.65f
};

static const OdometryLimits test_odometry = {
    .gyro_bias_rad_s = {0.0f, 0.0f, 0.002f}, .gyro_rate_error_rad_s = 0.0004f, .gyro_scale_error = 0.003f,
    .distance_error_per_m = 0.012f, .residual_drift_mps = 0.001f,
    .slip_disagreement_rad_s = 0.40f, .slip_drift_mps = 0.03f,
    .max_position_error_m = 0.85f, .max_heading_error_rad = 0.09f,
};

static TimedImu test_imu(uint32_t time_ms, float extra_yaw)
{
    return (TimedImu){.time_ms = time_ms, .imu = {
        .accel_mps2 = {0.0f, 0.0f, 9.80665f},
        .gyro_rad_s = {0.0f, 0.0f, test_odometry.gyro_bias_rad_s[2] + extra_yaw},
    }};
}

static void check_odometry(void)
{
    FieldOdometry odom;
    OdometryLimits limits = test_odometry;
    limits.gyro_bias_rad_s[2] = 0.0f;
    const FieldPose start = {.x_m = 2.1f, .y_m = 1.8f, .heading_rad = 3.10f,
                            .position_error_m = 0.006f, .heading_error_rad = 0.006f};
    uint32_t t = UINT32_MAX - 15u;
    TimedImu imu = {.time_ms = t, .imu = {.accel_mps2 = {-1.96133f, 0.0f, 9.608523f}}};
    assert(odometry_init(&odom, &limits, &start, &imu, t, t));
    const float yaw_rate = 0.38f;
    imu.imu.gyro_rad_s[0] = -0.20f * yaw_rate;
    imu.imu.gyro_rad_s[2] = sqrtf(0.96f) * yaw_rate;
    float real_x = start.x_m;
    float real_y = start.y_m;
    float real_yaw = start.heading_rad;
    for (unsigned i = 0; i < 400; ++i) {
        t += 5;
        imu.time_ms = t;
        const float turn = yaw_rate * (i == 0 ? 0.0025f : 0.005f);
        const float distance = 0.0012f;
        const WheelTravel sample = {.time_ms = t, .elapsed_ms = 5,
            .travel_m = {distance - turn * wheel_config.yaw_arm_m,
                         distance + turn * wheel_config.yaw_arm_m}};
        assert(odometry_update(&odom, &wheel_config, &sample, &imu, t));
        real_x += 0.99f * distance * cosf(real_yaw + 0.5f * turn);
        real_y += 0.99f * distance * sinf(real_yaw + 0.5f * turn);
        real_yaw += turn;
        assert(hypotf(real_x - odom.pose.x_m, real_y - odom.pose.y_m) <= odom.pose.position_error_m);
        assert(fabsf(remainderf(real_yaw - odom.pose.heading_rad, (float)(2.0 * PI))) < 0.002f);
    }
    assert(odom.pose.heading_rad < 0.0f);
    const float previous_heading = odom.pose.heading_rad;
    WheelTravel next = {.time_ms = t + 5, .elapsed_ms = 5};
    assert(odometry_update(&odom, &wheel_config, &next, &imu, t + 5));
    assert(odom.last_imu_ms == t && odom.last_gravity_ms == t);
    assert(fabsf(odom.pose.heading_rad - previous_heading - yaw_rate * 0.005f) < 0.00001f);
    next.time_ms += 5;
    assert(!odometry_update(&odom, &wheel_config, &next, &imu, t + 10));
    assert(odom.status == ODOM_SENSOR_FAULT);
    imu.time_ms = t + 10;
    assert(!odometry_update(&odom, &wheel_config, &next, &imu, t + 10));

    limits = test_odometry;
    limits.max_position_error_m = 0.025f;
    limits.slip_disagreement_rad_s = 0.10f;
    limits.slip_drift_mps = 0.20f;
    imu = test_imu(t, 0.0f);
    assert(odometry_init(&odom, &limits, &start, &imu, t, t));
    for (unsigned i = 0; i < 70 && odom.status == ODOM_VALID; ++i) {
        t += 5;
        imu.time_ms = t;
        const WheelTravel slip = {.time_ms = t, .elapsed_ms = 5, .travel_m = {0.001f, -0.001f}};
        (void)odometry_update(&odom, &wheel_config, &slip, &imu, t);
    }
    assert(odom.status == ODOM_ERROR_LIMIT);
    puts("Odometry: tilted gyro projection, angle/time wrap, synthetic arc in error corridor, stale IMU and slip budget");
}

static void check_field_limit(void)
{
    assert(field_speed_limit(&field_limit, 0.19f, 2.0f) == 0.0f);
    assert(field_speed_limit(&field_limit, 2.0f, 7.0f) == 0.0f);
    assert(field_speed_limit(&field_limit, NAN, 2.0f) == 0.0f);
    assert(field_speed_limit(&field_limit, 2.0f, 2.0f) == field_limit.max_speed_mps);
    float previous = 0.0f;
    for (unsigned i = 1; i < 1000; ++i) {
        float x = 0.20f + 0.001f * (float)i;
        float speed = field_speed_limit(&field_limit, x, 2.0f);
        float travel = speed * field_limit.stop_latency_s + speed * speed / (2.0f * field_limit.brake_mps2);
        assert(speed >= previous && travel <= x - 0.2f + 0.000001f);
        previous = speed;
    }
    const float x = 0.25f;
    const float isotropic = field_speed_limit(&field_limit, x, 2.0f);
    const float along = field_speed_limit_with_heading(&field_limit, x, 2.0f, 0.0f, 0.0f, (float)PI / 2.0f, 0.1f);
    assert(along > isotropic);
    assert(field_speed_limit_with_heading(&field_limit, x, 2.0f, 0.0f, 0.0f, 0.0f, 0.1f) == isotropic);
    assert(field_speed_limit_with_heading(&field_limit, x, 2.0f, 0.0f, 0.0f, 0.0f, 2.0f) == isotropic);
    assert(field_speed_limit_with_heading(&field_limit, 0.19f, 2.0f, 0.0f, 0.0f, (float)PI / 2.0f, 0.0f) == 0.0f);
    assert(field_speed_limit_with_heading(&field_limit, x, 2.0f, 0.0f, 0.0f, NAN, 0.1f) == 0.0f);
    assert(field_speed_limit_with_heading(&field_limit, x, 2.0f, 0.0f, 0.0f, 0.0f, -0.1f) == 0.0f);
    assert(field_speed_limit_with_heading(&field_limit, x, 2.0f, 0.0f, 0.0f, 100.0f, 0.1f) == isotropic);
    const float diagonal = field_speed_limit_with_heading(&field_limit, x, 2.0f, 0.0f, 0.0f,
                                                           (float)PI / 4.0f, 0.2f);
    const double diagonal_travel = (double)diagonal * field_limit.stop_latency_s +
        (double)diagonal * diagonal / (2.0 * field_limit.brake_mps2);
    assert(diagonal_travel * cos(PI / 4.0 - 0.2) <= 0.05 + 0.000001);
    assert(diagonal_travel * (cos(PI / 4.0) + 0.2) > 0.05);
    const float spreads[] = {0.0f, 0.001f, 0.07f, 0.32f, 0.8f, 1.57f};
    for (int angle = -180; angle <= 180; angle += 5) {
        const float heading = (float)angle * (float)(PI / 180.0);
        for (size_t i = 0; i < sizeof spreads / sizeof spreads[0]; ++i) {
            const float spread = spreads[i];
            const double speed = field_speed_limit_with_heading(&field_limit, x, 0.28f, 0.01f, 0.02f,
                                                               heading, spread);
            const double travel = speed * field_limit.stop_latency_s + speed * speed / (2.0 * field_limit.brake_mps2);
            for (int step = -20; step <= 20; ++step) {
                const double direction = (double)heading + (double)step * spread / 20.0;
                assert(travel * fabs(cos(direction)) <= x - 0.21 + 0.000001);
                assert(travel * fabs(sin(direction)) <= 0.28 - 0.22 + 0.000001);
            }
        }
    }
    puts("Field: stop distance in any heading, projected stopping cone, and invalid or out-of-bounds pose");
}

static void check_constant_gyro_scale(void)
{
    OdometryLimits limits = test_odometry;
    limits.gyro_rate_error_rad_s = 0.0002f;
    limits.gyro_scale_error = 0.001f;
    const FieldPose start = {.heading_rad = 3.12f, .position_error_m = 0.01f, .heading_error_rad = 0.005f};
    TimedImu imu = test_imu(0, 0.0f);
    FieldOdometry conventional, constant;
    assert(odometry_init(&conventional, &limits, &start, &imu, 0, 0));
    limits.constant_gyro_scale = true;
    assert(odometry_init(&constant, &limits, &start, &imu, 0, 0));

    double true_x[4] = {0.0}, true_y[4] = {0.0};
    double true_heading[4] = {
        (double)start.heading_rad - start.heading_error_rad, (double)start.heading_rad - start.heading_error_rad,
        (double)start.heading_rad + start.heading_error_rad, (double)start.heading_rad + start.heading_error_rad,
    };
    double previous_rate = 0.0;
    float error_before_reverse = 0.0f;
    for (uint32_t t = 5u; t <= 4005u; t += 5u) {
        const float turn_rate = t <= 2000u ? 0.8f : -0.8f;
        imu = test_imu(t, turn_rate);
        const float wheel_distance = t < 3100u ? 0.0005f : -0.0005f;
        const WheelTravel sample = {.time_ms = t, .elapsed_ms = 5u, .travel_m = {wheel_distance, wheel_distance}};
        const float previous_position_error = constant.independent_radial_error_m;
        assert(odometry_update(&conventional, &wheel_config, &sample, &imu, t));
        assert(odometry_update(&constant, &wheel_config, &sample, &imu, t));
        assert(constant.independent_radial_error_m >= previous_position_error);
        assert(constant.pose.x_m == conventional.pose.x_m && constant.pose.y_m == conventional.pose.y_m &&
               constant.pose.heading_rad == conventional.pose.heading_rad);
        const double measured = (previous_rate + (double)turn_rate) * 0.0025;
        for (unsigned i = 0; i < 4; ++i) {
            const double scale_error = (i % 2u == 0u ? -1.0 : 1.0) * limits.gyro_scale_error;
            const double turn = measured * (1.0 + scale_error);
            const double half = turn / 2.0;
            const double arc = half != 0.0 ? sin(half) / half : 1.0;
            true_x[i] += wheel_distance * arc * cos(true_heading[i] + half);
            true_y[i] += wheel_distance * arc * sin(true_heading[i] + half);
            true_heading[i] += turn;
            const double dx = fabs(true_x[i] - constant.pose.x_m);
            const double dy = fabs(true_y[i] - constant.pose.y_m);
            assert(dx <= constant.x_error_m && dy <= constant.y_error_m);
            assert(hypot(dx, dy) <= constant.pose.position_error_m);
            assert(fabs(remainder(true_heading[i] - constant.pose.heading_rad, 2.0 * PI)) <=
                   constant.pose.heading_error_rad);
        }
        previous_rate = turn_rate;
        if (t == 2000u) error_before_reverse = constant.pose.heading_error_rad;
    }
    assert(fabsf(constant.signed_gyro_turn_rad) < 0.01f);
    assert(constant.pose.heading_error_rad < error_before_reverse);
    assert(constant.pose.heading_error_rad > start.heading_error_rad);
    assert(conventional.pose.heading_error_rad > error_before_reverse);
    assert(constant.pose.position_error_m < conventional.pose.position_error_m);

    /* A return to the start cancels a fixed misalignment, not the time drift. */
    imu = test_imu(0, 0.0f);
    limits.gyro_rate_error_rad_s = 0.0f;
    assert(odometry_init(&constant, &limits, &start, &imu, 0, 0));
    for (uint32_t t = 5u; t <= 1000u; t += 5u) {
        imu = test_imu(t, 0.0f);
        const float distance = t <= 500u ? 0.002f : -0.002f;
        const WheelTravel travel = {.time_ms = t, .elapsed_ms = 5u, .travel_m = {distance, distance}};
        assert(odometry_update(&constant, &wheel_config, &travel, &imu, t));
        if (t == 500u) assert(constant.pose.position_error_m > constant.independent_radial_error_m + 0.0009f);
    }
    assert(fabsf(constant.pose.position_error_m - constant.independent_radial_error_m) < 0.000001f);
    puts("Odometry: paired start-angle and gyro-scale extremes across turns and a return to start");
}

static void check_constant_wheel_scale(void)
{
    OdometryLimits limits = test_odometry;
    limits.gyro_rate_error_rad_s = 0.0f;
    limits.gyro_scale_error = 0.001f;
    limits.distance_error_per_m = 0.0f;
    limits.residual_drift_mps = 0.0f;
    limits.slip_drift_mps = 0.0f;
    limits.constant_wheel_scale_error = 0.02f;
    const FieldPose start = {.heading_rad = 0.60f, .position_error_m = 0.0001f, .heading_error_rad = 0.012f};
    TimedImu imu = test_imu(0, 0.0f);
    FieldOdometry odom;
    assert(!odometry_init(&odom, &limits, &start, &imu, 0, 0));
    limits.constant_gyro_scale = true;
    assert(odometry_init(&odom, &limits, &start, &imu, 0, 0));

    double true_x[8] = {0}, true_y[8] = {0}, true_heading[8];
    for (unsigned i = 0; i < 8; ++i) {
        true_heading[i] = (double)start.heading_rad + ((i & 1u) ? 1.0 : -1.0) * start.heading_error_rad;
    }
    float previous_rate = 0.0f;
    for (uint32_t t = 5u; t <= 2000u; t += 5u) {
        const float turn_rate = t <= 500u ? 0.8f : (t <= 1000u ? 0.0f : -0.6f);
        const float distance = t <= 1000u ? 0.0025f : -0.0025f;
        imu = test_imu(t, turn_rate);
        const WheelTravel travel = {.time_ms = t, .elapsed_ms = 5u, .travel_m = {distance, distance}};
        assert(odometry_update(&odom, &wheel_config, &travel, &imu, t));
        for (unsigned i = 0; i < 8; ++i) {
            const double rate_scale = 1.0 + ((i & 2u) ? 1.0 : -1.0) * limits.gyro_scale_error;
            const double travel_scale = 1.0 + ((i & 4u) ? 1.0 : -1.0) * limits.constant_wheel_scale_error;
            const double half = (previous_rate + (double)turn_rate) * 0.00125 * rate_scale;
            const double arc = half != 0.0 ? sin(half) / half : 1.0;
            true_x[i] += distance * travel_scale * arc * cos(true_heading[i] + half);
            true_y[i] += distance * travel_scale * arc * sin(true_heading[i] + half);
            true_heading[i] += 2.0 * half;
            const double dx = fabs(true_x[i] - odom.pose.x_m);
            const double dy = fabs(true_y[i] - odom.pose.y_m);
            assert(dx <= odom.x_error_m && dy <= odom.y_error_m);
            assert(hypot(dx, dy) <= odom.pose.position_error_m);
        }
        previous_rate = turn_rate;
    }
    puts("Odometry: joint wheel-scale, gyro-scale and start-heading extremes on forward and reverse arcs");
}

static void check_rate_integral(void)
{
    OdometryLimits limits = test_odometry;
    limits.gyro_rate_error_rad_s = 0.005f;
    limits.gyro_scale_error = 0.001f;
    limits.constant_wheel_scale_error = 0.0f;
    limits.distance_error_per_m = limits.residual_drift_mps = limits.slip_drift_mps = 0.0f;
    limits.max_heading_error_rad = 0.30f;
    const FieldPose start = {.heading_rad = 3.02f, .heading_error_rad = 0.01f,
                             .position_error_m = 0.0005f};
    TimedImu imu = test_imu(0u, 0.0f);
    FieldOdometry reference, candidate;
    limits.bound_gyro_rate_by_displacement = true;
    assert(!odometry_init(&candidate, &limits, &start, &imu, 0u, 0u));
    limits.constant_gyro_scale = true;
    assert(odometry_init(&candidate, &limits, &start, &imu, 0u, 0u));
    limits.bound_gyro_rate_by_displacement = false;
    assert(odometry_init(&reference, &limits, &start, &imu, 0u, 0u));
    double xs[8] = {0}, ys[8] = {0}, headings[8];
    for (unsigned i = 0; i < 8u; ++i) {
        headings[i] = (double)start.heading_rad + ((i & 1u) ? 1.0 : -1.0) * start.heading_error_rad;
    }
    double previous_rate = 0.0;
    for (uint32_t t = 5u; t <= 16000u; t += 5u) {
        const float turn_rate = t <= 6000u ? 0.62f : -0.71f;
        const float signed_wheel_distance = ((t / 1900u) % 2u ? -0.0017f : 0.0017f);
        const WheelTravel travel = {.time_ms = t, .elapsed_ms = 5u,
                                    .travel_m = {signed_wheel_distance, signed_wheel_distance}};
        imu = test_imu(t, turn_rate);
        assert(odometry_update(&reference, &wheel_config, &travel, &imu, t));
        assert(odometry_update(&candidate, &wheel_config, &travel, &imu, t));
        assert(candidate.pose.x_m == reference.pose.x_m && candidate.pose.y_m == reference.pose.y_m &&
               candidate.pose.heading_error_rad == reference.pose.heading_error_rad);
        const double measured_turn = (previous_rate + turn_rate) * 0.0025;
        const double distance = signed_wheel_distance / (double)wheel_config.forward_scale;
        for (unsigned i = 0; i < 8u; ++i) {
            const double scale = 1.0 + ((i & 2u) ? 1.0 : -1.0) * limits.gyro_scale_error;
            const double bias = ((i & 4u) ? -1.0 : 1.0) * limits.gyro_rate_error_rad_s;
            for (unsigned half = 0; half < 2u; ++half) {
                /* Reverse the rate error within some intervals as well as across the run. */
                const double error = (t / 311u + half + i) % 3u == 0u ? -bias : bias;
                const double turn = 0.5 * measured_turn * scale + 0.0025 * error;
                const double arc = sin(0.5 * turn) / (0.5 * turn);
                xs[i] += 0.5 * distance * arc * cos(headings[i] + 0.5 * turn);
                ys[i] += 0.5 * distance * arc * sin(headings[i] + 0.5 * turn);
                headings[i] += turn;
            }
            const double x = fabs(xs[i] - candidate.pose.x_m), y = fabs(ys[i] - candidate.pose.y_m);
            assert(x <= candidate.x_error_m && y <= candidate.y_error_m &&
                   hypot(x, y) <= candidate.pose.position_error_m);
            assert(fabs(remainder(headings[i] - candidate.pose.heading_rad, 2.0 * PI)) <= candidate.pose.heading_error_rad);
        }
        previous_rate = turn_rate;
    }
    assert(candidate.pose.position_error_m < 0.5f * reference.pose.position_error_m);
    puts("Odometry: displacement integral covers changing gyro-rate error on forward and reverse arcs");
}

static void check_odometry_axis_error(void)
{
    /* Project actual heading offsets across all quadrants, including a wrap
     * and arcs in either direction. Keep other error terms at zero. */
    for (int degrees = -180; degrees < 180; degrees += 5) {
        for (int turn_sign = -1; turn_sign <= 1; turn_sign += 2) {
            const float heading = (float)((double)degrees * PI / 180.0);
            const FieldPose anchor = {.heading_rad = heading, .heading_error_rad = 0.20f};
            OdometryLimits limits = test_odometry;
            limits.gyro_rate_error_rad_s = 0.0f;
            limits.gyro_scale_error = 0.0f;
            limits.distance_error_per_m = 0.0f;
            limits.residual_drift_mps = 0.0f;
            limits.slip_drift_mps = 0.0f;
            limits.max_heading_error_rad = 0.30f;
            FieldOdometry odom;
            TimedImu imu = test_imu(0, 0.0f);
            assert(odometry_init(&odom, &limits, &anchor, &imu, 0, 0));
            const float distance = 0.004f * (float)turn_sign;
            const WheelTravel travel = {.time_ms = 5u, .elapsed_ms = 5u, .travel_m = {distance, distance}};
            imu = test_imu(5u, 4.0f * (float)turn_sign);
            assert(odometry_update(&odom, &wheel_config, &travel, &imu, 5u));
            for (int step = 0; step <= 20; ++step) {
                const float nominal = heading + 0.01f * (float)turn_sign * (float)step / 20.0f;
                for (int offset = -20; offset <= 20; ++offset) {
                    const float actual = nominal + 0.01f * (float)offset;
                    const float travel_m = fabsf(distance) / wheel_config.forward_scale;
                    assert(travel_m * fabsf(cosf(actual) - cosf(nominal)) <= odom.x_error_m + 1e-8f);
                    assert(travel_m * fabsf(sinf(actual) - sinf(nominal)) <= odom.y_error_m + 1e-8f);
                }
            }
        }
    }
    for (int sign = -1; sign <= 1; sign += 2) {
        FieldOdometry radial, projected;
        OdometryLimits limits = test_odometry;
        const FieldPose anchor = {.x_m = 1.0f, .y_m = 2.0f, .heading_rad = (float)(PI * 0.5),
                                  .heading_error_rad = 0.01f};
        TimedImu imu = test_imu(0, 0.0f);
        assert(odometry_init(&radial, &limits, &anchor, &imu, 0, 0));
        limits.lateral_error_per_m = 0.003f;
        assert(odometry_init(&projected, &limits, &anchor, &imu, 0, 0));
        float truth[WHEEL_COUNT] = {anchor.x_m, anchor.y_m};
        float previous_heading = anchor.heading_rad;
        for (uint32_t t = 5; t <= 500; t += 5) {
            imu = test_imu(t, 0.38f);
            const float distance = 0.0008f * (float)sign;
            const WheelTravel travel = {.time_ms = t, .elapsed_ms = 5u,
                .travel_m = {distance - 0.0001f, distance + 0.0001f}};
            assert(odometry_update(&radial, &wheel_config, &travel, &imu, t));
            assert(odometry_update(&projected, &wheel_config, &travel, &imu, t));
            assert(radial.pose.position_error_m == projected.pose.position_error_m);
            assert(radial.pose.x_m == projected.pose.x_m && radial.pose.y_m == projected.pose.y_m);
            assert(projected.y_error_m <= radial.y_error_m);
            const float middle = 0.5f * (projected.pose.heading_rad + previous_heading);
            const float forward_error = 0.011f * distance / wheel_config.forward_scale;
            const float sideways_error = 0.0029f * fabsf(distance) / wheel_config.forward_scale;
            truth[0] += cosf(middle) * forward_error - sinf(middle) * sideways_error;
            truth[1] += sinf(middle) * forward_error + cosf(middle) * sideways_error;
            assert(fabsf(truth[0] - anchor.x_m) <= projected.x_error_m);
            assert(fabsf(truth[1] - anchor.y_m) <= projected.y_error_m);
            previous_heading = projected.pose.heading_rad;
        }
        assert(projected.x_error_m < 0.8f * radial.x_error_m);
    }
    puts("Odometry axis error: measured lateral bound reduces only axis uncertainty, with unchanged pose and radial cap");
}

static void check_navigation_overspeed(void)
{
    NavigationConfig config = {.field = field_limit, .odometry = test_odometry, .speed_error_mps = 0.02f};
    config.field.max_speed_mps = 0.20f;
    const FieldPose anchor = {.x_m = 2.0f, .y_m = 2.0f};
    WheelPlant plant = {.config = &wheel_config, .supply = 1.0};
    const WheelBoard board = {&plant, plant_gate, plant_effort, plant_heartbeat};
    for (unsigned trial = 0; trial < 4u; ++trial) {
        const int sign = trial % 2u == 0 ? -1 : 1;
        const bool preserve = trial >= 2u;
        config.preserve_lock_on_overspeed = preserve;
        BodyNavigation nav;
        WheelEncoders enc = {.valid = true};
        TimedImu imu = test_imu(0, 0.0f);
        assert(navigation_init(&nav, &config, &anchor, &wheel_config, &board, &enc, &imu, SESSION, 0));
        BodyInputs inputs = healthy_inputs();
        for (uint16_t seq = 1; seq <= 13; ++seq) {
            enc.time_ms += 5;
            imu.time_ms = enc.time_ms;
            inputs.start_permitted = seq >= 6;
            assert(send_frame(&nav.wheels.drive.mission, enc.time_ms, SESSION, seq, true, 0, 0));
            (void)navigation_tick(&nav, &inputs, &enc, &imu, enc.time_ms);
        }
        assert(plant.gate);
        const uint32_t epoch = nav.wheels.drive.mission.head_lock_epoch;
        enc.time_ms += 5;
        imu.time_ms = enc.time_ms;
        enc.counts[WHEEL_LEFT] += (uint32_t)(sign * 9);
        enc.counts[WHEEL_RIGHT] -= (uint32_t)(sign * 9);
        assert(navigation_tick(&nav, &inputs, &enc, &imu, enc.time_ms).mode == BODY_HOLD);
        assert(fabsf(nav.wheels.wheel[WHEEL_LEFT].speed_mps) < config.field.max_speed_mps - config.speed_error_mps);
        assert(nav.field_overspeed && nav.safe_speed_mps == 0.0f && !plant.gate);
        assert(plant.effort[WHEEL_LEFT] == 0.0f && plant.effort[WHEEL_RIGHT] == 0.0f);
        assert(nav.wheels.drive.mission.head_lock_epoch == epoch + (preserve ? 0u : 1u));
        for (uint16_t seq = 14; seq <= 16; ++seq) {
            enc.time_ms += 5;
            imu.time_ms = enc.time_ms;
            assert(send_frame(&nav.wheels.drive.mission, enc.time_ms, SESSION, seq, true, 0, 0));
            const BodyCommand command = navigation_tick(&nav, &inputs, &enc, &imu, enc.time_ms);
            assert(command.drive_enabled == (preserve || seq == 16));
            if (preserve && seq == 14u) {
                assert(command.speed_mps <= BODY_ACCEL_MPS2 * 0.005f);
            }
            assert(!nav.field_overspeed);
        }
        if (preserve) {
            enc.time_ms += 5;
            imu.time_ms = enc.time_ms;
            enc.counts[WHEEL_LEFT] += (uint32_t)(sign * 9);
            enc.counts[WHEEL_RIGHT] -= (uint32_t)(sign * 9);
            assert(send_frame(&nav.wheels.drive.mission, enc.time_ms, SESSION, 17, false, 0, 0));
            assert(!navigation_tick(&nav, &inputs, &enc, &imu, enc.time_ms).drive_enabled);
            assert(nav.field_overspeed && nav.wheels.drive.mission.lock_frames == 0u);
            for (uint16_t seq = 18; seq <= 20; ++seq) {
                enc.time_ms += 5;
                imu.time_ms = enc.time_ms;
                assert(send_frame(&nav.wheels.drive.mission, enc.time_ms, SESSION, seq, true, 0, 0));
                assert(navigation_tick(&nav, &inputs, &enc, &imu, enc.time_ms).drive_enabled == (seq == 20u));
            }
        }
    }
    puts("Field overspeed: raw forward/reverse speed closes both outputs; the optional lock survives a speed-only hold, but not loss of light");
}

static void check_navigation_range_after_relock(void)
{
    const NavigationConfig config = {.field = field_limit, .odometry = test_odometry,
        .head_timing = {.use_history = true},
        .bearing_range = {.enabled = true, .use_for_speed = true, .optical_error_rad = 0.02f,
            .min_baseline_m = 0.12f, .parallax_margin_rad = 0.08f, .max_span_m = 0.40f, .window_ms = 900u}};
    const FieldPose anchor = {.x_m = 2.0f, .y_m = 2.0f};
    WheelPlant plant = {.config = &wheel_config, .supply = 1.0};
    const WheelBoard board = {&plant, plant_gate, plant_effort, plant_heartbeat};
    WheelEncoders enc = {.valid = true};
    TimedImu imu = test_imu(0u, 0.0f);
    BodyNavigation nav;
    assert(navigation_init(&nav, &config, &anchor, &wheel_config, &board, &enc, &imu, SESSION, 0u));
    BodyInputs inputs = healthy_inputs();
    BodyMission *mission = &nav.wheels.drive.mission;
    for (uint16_t seq = 1; seq <= 13u; ++seq) {
        enc.time_ms += 5u;
        imu.time_ms = enc.time_ms;
        inputs.start_permitted = seq >= 6u;
        assert(send_frame(mission, enc.time_ms, SESSION, seq, true, 0, 0));
        (void)navigation_tick(&nav, &inputs, &enc, &imu, enc.time_ms);
    }
    assert(plant.gate && nav.bearing_tracker.count == 1u);
    const float motion_speed_bound = wheel_config.max_feedback_mps / wheel_config.forward_scale +
                                     config.speed_error_mps;
    const BearingRange old_track = {.count = 3u, .rays = {
        {.x_m = 1.0f, .y_m = 2.0f, .time_ms = 30u, .angle_rad = 0.0f, .angle_error_rad = 0.025f},
        {.x_m = 1.5f, .y_m = 2.15f, .time_ms = 45u, .angle_rad = -0.165f, .angle_error_rad = 0.025f},
        {.x_m = 2.0f, .y_m = 2.45f, .time_ms = 60u, .angle_rad = -0.844f, .angle_error_rad = 0.025f},
    }};
    nav.bearing_tracker = old_track;
    assert(send_frame(mission, 70u, SESSION, 15u, true, 0, 0)); /* One dropped frame preserves lock. */
    enc.time_ms = imu.time_ms = 70u;
    assert(navigation_tick(&nav, &inputs, &enc, &imu, 70u).local_range_approach);
    assert(nav.bearing_tracker.count == 3u);
    const BeaconRangeBounds fresh = nav.estimated_range;
    enc.time_ms = imu.time_ms = 75u;
    assert(navigation_tick(&nav, &inputs, &enc, &imu, 75u).local_range_approach);
    assert(fabsf(nav.estimated_range.lower_m - (fresh.lower_m - motion_speed_bound * 0.005f)) < 0.000001f);
    assert(fabsf(nav.estimated_range.upper_m - (fresh.upper_m + motion_speed_bound * 0.005f)) < 0.000001f);

    /* A loss and three new frames all arrive before the next navigation tick. */
    assert(send_frame(mission, 76u, SESSION, 16u, false, 0, 0));
    for (uint16_t seq = 17u; seq <= 19u; ++seq) {
        assert(send_frame(mission, 79u + 3u * (seq - 17u), SESSION, seq, true, 0, 5u));
    }
    assert(mission->lock_frames == HEAD_LOCK_FRAMES);
    enc.time_ms = imu.time_ms = 85u;
    const BodyCommand command = navigation_tick(&nav, &inputs, &enc, &imu, 85u);
    assert(command.drive_enabled && !command.local_range_approach);
    assert(!nav.estimated_range.valid && nav.bearing_tracker.count == 1u);
    const float ray_error = nav.odometry.pose.position_error_m + motion_speed_bound * 0.005f;
    assert(fabsf(nav.bearing_tracker.rays[0].position_error_m - ray_error) < 0.000001f);
    puts("Bearing range: motion widens aged intervals and ray origins; relock between ticks clears the previous lamp");
}

static void check_timed_head_heading(void)
{
    const uint32_t start = UINT32_MAX - 90u;
    NavigationConfig config = {.field = field_limit, .odometry = test_odometry,
        .speed_error_mps = 0.02f, .approach = {.no_range_mps = 0.37f, .crossing_mps = 0.24f, .range_error_m = 0.02f},
        .head_timing = {.use_history = true, .head_to_body_yaw_rad = 0.08f, .transport_ms = 7u,
                        .transport_uncertainty_ms = 3u}};
    config.field.brake_mps2 = 0.36f;
    const FieldPose anchor = {.x_m = 2.0f, .y_m = 2.0f, .heading_rad = 3.08f};
    WheelPlant plant = {.config = &wheel_config, .supply = 1.0};
    const WheelBoard board = {&plant, plant_gate, plant_effort, plant_heartbeat};
    WheelEncoders encoders = plant_step(&plant, start);
    TimedImu imu = test_imu(start, 0.0f);
    BodyNavigation nav;
    assert(navigation_init(&nav, &config, &anchor, &wheel_config, &board, &encoders, &imu, SESSION, start));
    BodyInputs inputs = healthy_inputs();
    float yaw[41] = {anchor.heading_rad};
    float previous_rate = 0.0f;
    for (unsigned i = 1; i <= 40; ++i) {
        const uint32_t now = start + i * 5u;
        const float rate = i <= 12 ? 1.2f : (i <= 24 ? -0.9f : 0.3f);
        yaw[i] = yaw[i - 1] + (previous_rate + rate) * 0.0025f;
        previous_rate = rate;
        inputs.start_permitted = i >= 14;
        imu = test_imu(now, rate);
        encoders = plant_step(&plant, now);
        const uint16_t range_mm = i == 26u ? 285u : 340u;
        assert(send_range_frame(&nav.wheels.drive.mission, now, SESSION, (uint16_t)i, true, 0, 57, range_mm));
        const BodyCommand command = navigation_tick(&nav, &inputs, &encoders, &imu, now);
        if (i * 5u < 67u) {
            assert(!nav.head_reference_valid && !command.drive_enabled);
        } else {
            /* Total age is 64 ms; the sample lies 1 ms after its older 5 ms heading. */
            const unsigned older = (i * 5u - 64u) / 5u;
            const float expected = config.head_timing.head_to_body_yaw_rad +
                                   0.8f * yaw[older] + 0.2f * yaw[older + 1u] - yaw[i];
            assert(nav.head_reference_valid && fabsf(nav.head_to_body_now_rad - expected) < 0.000015f);
            assert(nav.head_timing_error_rad > 0.0f && nav.head_timing_error_rad < 0.004f);
            if (i == 25) {
                assert(command.mode == BODY_APPROACH && plant.gate);
                const float motion = (wheel_config.max_feedback_mps / wheel_config.forward_scale +
                                      config.speed_error_mps) * 0.067f;
                const float distance = 0.340f - BODY_APPROACH_RADIUS_M - config.approach.range_error_m - motion;
                const float cap = command.approach_cap_mps;
                const float crossing = config.approach.crossing_mps;
                assert(command.ranged_approach && cap > crossing);
                const float needed = cap * config.field.stop_latency_s +
                    (cap * cap - crossing * crossing) / (2.0f * config.field.brake_mps2);
                assert(fabsf(needed - distance) < 0.00001f);
                assert(fabsf(command.yaw_rate_rad_s - expected * BODY_YAW_GAIN_PER_S) < 0.00004f);
                assert(fabsf(expected - (config.head_timing.head_to_body_yaw_rad - rate * 0.064f)) > 0.04f);
            }
            if (i == 26u) {
                assert(command.ranged_approach && command.approach_cap_mps == config.approach.crossing_mps);
            }
        }
    }

    uint32_t now = start + 205u;
    encoders = plant_step(&plant, now);
    imu = test_imu(now, 0.3f);
    assert(!send_frame(&nav.wheels.drive.mission, now, SESSION, 41, true, 0, 94));
    assert(navigation_tick(&nav, &inputs, &encoders, &imu, now).mode == BODY_HOLD);
    assert(!nav.head_reference_valid && !plant.gate);

    now += 15u;
    encoders = plant_step(&plant, now);
    imu = test_imu(now, 0.3f);
    assert(send_frame(&nav.wheels.drive.mission, now, SESSION, 42, true, 0, 0));
    assert(navigation_tick(&nav, &inputs, &encoders, &imu, now).mode == BODY_HOLD);
    assert(!nav.head_reference_valid && nav.heading_count == 1);
    puts("Head timing: changing yaw, angle/time wraps, interpolation, expired transport and history gap");
}

static void check_bearing_age_without_history(void)
{
    const NavigationConfig config = {.field = field_limit, .odometry = test_odometry,
        .head_timing = {.transport_ms = 5u, .transport_uncertainty_ms = 2u}};
    const FieldPose anchor = {.x_m = 2.0f, .y_m = 2.0f};
    WheelPlant plant = {.config = &wheel_config, .supply = 1.0};
    const WheelBoard board = {&plant, plant_gate, plant_effort, plant_heartbeat};
    WheelEncoders enc = {.valid = true};
    TimedImu imu = test_imu(0, 0.0f);
    BodyNavigation nav;
    assert(navigation_init(&nav, &config, &anchor, &wheel_config, &board, &enc, &imu, SESSION, 0));
    BodyInputs inputs = healthy_inputs();
    for (uint16_t seq = 1; seq <= 13; ++seq) {
        enc.time_ms += 5;
        imu.time_ms = enc.time_ms;
        inputs.start_permitted = seq >= 6;
        assert(send_frame(&nav.wheels.drive.mission, enc.time_ms, SESSION, seq, true, 0, 87));
        (void)navigation_tick(&nav, &inputs, &enc, &imu, enc.time_ms);
    }
    assert(plant.gate && nav.head_reference_valid);
    enc.time_ms += 5;
    imu.time_ms = enc.time_ms;
    assert(!send_frame(&nav.wheels.drive.mission, enc.time_ms, SESSION, 14, true, 0, 93));
    assert(navigation_tick(&nav, &inputs, &enc, &imu, enc.time_ms).mode == BODY_HOLD);
    assert(!plant.gate && !nav.head_reference_valid);
}

static void check_navigation_trace(void)
{
    static NavigationTrace local;
    navigation_trace_reset(&local, SESSION + 1);
    NavigationTraceSample sample = {.mode = BODY_WAIT_BEACON};
    for (uint32_t i = 0; i < NAV_TRACE_CAPACITY + 7u; ++i) {
        sample.time_ms = UINT32_MAX - 20u + 5u * i;
        navigation_trace_append(&local, &sample);
    }
    assert(local.header.trigger == NAV_TRACE_NONE);
    local.header.freeze_requested = 1u;
    navigation_trace_append(&local, &sample);
    assert(local.header.frozen == 1u && local.header.trigger == NAV_TRACE_MANUAL);
    assert(local.header.written == NAV_TRACE_CAPACITY + 8u && local.header.trigger_index == local.header.written);
    const uint32_t oldest_slot = (local.header.written - NAV_TRACE_CAPACITY) % NAV_TRACE_CAPACITY;
    assert(local.samples[oldest_slot].index == 9u);
    navigation_trace_append(&local, &sample);
    assert(local.header.written == NAV_TRACE_CAPACITY + 8u);
    navigation_trace_reset(&local, SESSION + 2);
    assert(local.header.written == 0u && local.header.frozen == 0u && local.header.trigger == NAV_TRACE_NONE);
    sample.mode = BODY_FAULT;
    navigation_trace_append(&local, &sample);
    assert(local.header.trigger == NAV_TRACE_FAULT && local.header.trigger_index == 1u);

    uint32_t now = 0;
    WheelEncoders encoders = {.valid = true};
    TimedImu imu = test_imu(now, 0.0f);
    assert(rt1186_navigation_bench_start(&encoders, &imu, SESSION, now));
    for (uint16_t i = 1; i <= 53; ++i) {
        now += 5;
        encoders.time_ms = now;
        imu.time_ms = now;
        if (i <= 30u) {
            const HeadFrame frame = {.session = SESSION, .sequence = i, .detected = true,
                                     .quality = 83, .bearing_cdeg = 1500};
            uint8_t bytes[HEAD_FRAME_SIZE];
            assert(head_frame_encode(&frame, bytes));
            rt1186_navigation_bench_receive(bytes, now);
            if (i == 29u) {
                rt1186_navigation_bench_receive(bytes, now); /* Duplicate sequence. */
            }
        } else if (i == 31u) {
            rt1186_navigation_bench_note_bad_candidates(2u);
        }
        (void)rt1186_navigation_bench_tick(&encoders, &imu, i >= 6u, false, true, 0u, now);
    }
    const volatile NavigationTrace *trace = &rt1186_navigation_trace;
    assert(trace->header.version == 6u && trace->header.sample_bytes == 132u);
    assert(trace->header.trigger == NAV_TRACE_HOLD && trace->header.trigger_index == 46u);
    assert(trace->samples[44].flags & NAV_TRACE_GATE_REQUEST);
    assert((trace->samples[45].flags & NAV_TRACE_GATE_REQUEST) == 0u);
    assert(trace->samples[45].mode == BODY_HOLD && trace->samples[45].head_age_ms == 82u);
    assert(trace->samples[45].head_rx_age_ms == 80u && trace->samples[45].head_uart_errors == 0u);
    assert(trace->samples[30].flags & NAV_TRACE_GATE_REQUEST);
    assert(trace->samples[30].head_bad_candidates == 2u && trace->samples[30].head_rejected_frames == 1u);
    assert(trace->samples[45].head_bad_candidates == 2u && trace->samples[45].head_rejected_frames == 1u);
    assert(trace->samples[44].head_lock_frames == HEAD_LOCK_FRAMES && trace->samples[45].head_lock_frames == 0u);
#if defined(RT1186_SHADOW_INTERIOR_ARC)
    assert(trace->samples[44].steering_bias_rad > 0.0f);
#else
    assert(trace->samples[44].steering_bias_rad == 0.0f);
#endif
    assert(trace->samples[45].steering_bias_rad == 0.0f);

    for (uint32_t i = 54; i <= 130u; ++i) {
        now += 5;
        encoders.time_ms = now;
        imu.time_ms = now;
        (void)rt1186_navigation_bench_tick(&encoders, &imu, true, true, false, 2u, now);
    }
    assert(trace->samples[53].mode == BODY_STOPPED && trace->samples[53].guard == 2u);
    assert(trace->samples[53].flags & NAV_TRACE_STOP_INPUT);
    assert(trace->header.frozen == 1u && trace->header.written == 126u);

    assert(rt1186_navigation_bench_start(&encoders, &imu, SESSION, now));
    for (uint16_t i = 1; i <= 36; ++i) {
        now += 5u;
        encoders.time_ms = now;
        imu.time_ms = now;
        if (i == 31u) {
            rt1186_navigation_bench_link_error();
        } else {
            const HeadFrame frame = {.session = SESSION, .sequence = i, .detected = i != 36u,
                                     .quality = i == 36u ? 0u : 83u};
            uint8_t bytes[HEAD_FRAME_SIZE];
            assert(head_frame_encode(&frame, bytes));
            rt1186_navigation_bench_receive(bytes, now);
        }
        (void)rt1186_navigation_bench_tick(&encoders, &imu, i >= 6u, false, true, 0u, now);
    }
    assert(trace->header.trigger == NAV_TRACE_HOLD && trace->header.trigger_index == 31u);
    assert(trace->samples[30].head_uart_errors == 1u && trace->samples[30].head_lock_frames == 0u);
    assert(trace->samples[30].head_bad_candidates == 0u && trace->samples[30].head_rejected_frames == 0u);
    assert(trace->samples[30].heading_error_rad > trace->samples[0].heading_error_rad);
    assert(trace->samples[30].x_error_m > 0.0f && trace->samples[30].y_error_m > 0.0f);
    assert(trace->samples[30].x_error_m <= trace->samples[30].position_error_m);
    assert(trace->samples[30].y_error_m <= trace->samples[30].position_error_m);
    assert(trace->samples[30].head_rx_age_ms == 5u && !(trace->samples[30].flags & NAV_TRACE_HEAD_FRESH));
    assert(trace->samples[31].head_lock_frames == 1u && trace->samples[32].head_lock_frames == 2u);
    assert(trace->samples[33].head_lock_frames == HEAD_LOCK_FRAMES);
    assert(trace->samples[35].head_uart_errors == 1u && trace->samples[35].head_rx_age_ms == 0u);
    assert((trace->samples[35].flags & NAV_TRACE_HEAD_FRESH) && !(trace->samples[35].flags & NAV_TRACE_DETECTED));

    assert(rt1186_navigation_bench_start(&encoders, &imu, SESSION, now));
    for (uint16_t i = 1; i <= 34; ++i) {
        now += 5u;
        encoders.time_ms = now;
        imu.time_ms = now;
        const HeadFrame frame = {.session = SESSION, .sequence = i, .detected = true, .quality = 83,
                                 .sample_age_ms = i == 31u ? HEAD_MAX_SAMPLE_AGE_MS : 0u};
        uint8_t bytes[HEAD_FRAME_SIZE];
        assert(head_frame_encode(&frame, bytes));
        rt1186_navigation_bench_receive(bytes, now);
        (void)rt1186_navigation_bench_tick(&encoders, &imu, i >= 6u, false, true, 0u, now);
    }
    assert(trace->samples[29].flags & NAV_TRACE_GATE_REQUEST);
    assert(trace->samples[30].mode == BODY_HOLD && !(trace->samples[30].flags & NAV_TRACE_GATE_REQUEST));
    assert(trace->samples[30].head_rejected_frames == 1u && trace->samples[30].head_lock_frames == 0u);
    assert(!(trace->samples[31].flags & NAV_TRACE_GATE_REQUEST) && trace->samples[31].head_lock_frames == 1u);
    assert(!(trace->samples[32].flags & NAV_TRACE_GATE_REQUEST) && trace->samples[32].head_lock_frames == 2u);
    assert(trace->samples[33].flags & NAV_TRACE_GATE_REQUEST);
    puts("Navigation trace: ring wrap, manual freeze, terminal fault, live link timeout, stop and post-trigger capture");
}

typedef enum {
    COURSE_IDEAL, COURSE_WHEELS, COURSE_NAVIGATION, COURSE_ODOMETRY_LIMIT,
    COURSE_GYRO_BOUNDS, COURSE_WHEEL_BOUNDS, COURSE_COMBINED_BOUNDS, COURSE_DIRECTIONAL_STOP, COURSE_LATERAL_ERROR,
    COURSE_EDGE_DYNAMICS, COURSE_CONSTANT_GYRO_SCALE, COURSE_CONSTANT_WHEEL_SCALE, COURSE_RATE_INTEGRAL
} CourseModel;
typedef enum { COURSE_FINISHED, COURSE_POSITION_LIMIT, COURSE_FIELD_HOLD, COURSE_TIMEOUT,
               COURSE_CLEARANCE_BREACH, COURSE_WHEEL_FAULT } CourseOutcome;
#ifdef TEST_SWEEP_UART_PHASE
typedef struct {
    unsigned windows, dropped, delivered, double_ticks, max_gap, max_age;
    unsigned crossings, stale_bearings, first_drive_ms;
#ifdef TEST_MOUNT_DEG
    unsigned near_drive, near_wrong, near_reverse;
    double near_abs_deg, near_peak_deg;
#endif
} OpticalStats;
#endif
typedef struct {
    uint32_t time_ms;
#ifdef TEST_SWEEP_UART_PHASE
    OpticalStats optical;
#endif
    size_t triggers;
    CourseOutcome outcome;
    BodyMode final_mode;
    float field_cap_mps;
    float position_error_m;
    float yaw_rate_rad_s;
    double target_distance_m;
    unsigned additional_hold_ticks;
    double min_clearance_m, outage_travel_m, finish_travel_m;
    uint32_t finish_settle_ms;
    uint32_t handover_blackout_start_ms, handover_gate_off_delay_ms, handover_resume_delay_ms;
    WheelFault wheel_fault;
    bool has_field_diagnostics;
    double x_min_reserve_m, x_max_reserve_m, y_min_reserve_m, y_max_reserve_m;
    double final_x_m, final_y_m, estimated_x_m, estimated_y_m;
    double x_error_m, y_error_m, closest_target_distance_m;
    unsigned target_observations, target_unusable_observations, target_max_inside_ticks;
    unsigned target_required_inside_ticks, last_head_lock_frames, last_head_quality;
    bool last_head_fresh, last_head_detected, last_head_reference_valid;
    unsigned mixed_windows, mixed_false_detections;
    unsigned shell_windows, shell_no_detection, shell_bad_bearing, max_missed_frames;
} CourseResult;

typedef struct {
    uint32_t seed;
    double start_dx_m, start_dy_m, start_yaw_error_rad;
    double true_travel_scale, gyro_scale, gyro_bias_rad_s;
    double changing_wheel_error, side_slip;
    double trigger_radius_m, head_swing_deg;
    double wheel_coast_mps2;
    bool interior_arc;
    uint32_t reverse_timeout_ms;
    unsigned trigger_ticks;
    uint32_t outage_start_ms, outage_end_ms;
    uint32_t handover_switch, handover_outage_ms;
    uint32_t lamp_gap_ms[4];
    const FieldPose *surveyed_start;
} CourseConditions;

static const CourseConditions nominal_course = {
    .seed = 12345u, .true_travel_scale = 0.995, .gyro_scale = 1.0008, .gyro_bias_rad_s = 0.00015,
    .outage_start_ms = 5000u, .outage_end_ms = 5250u,
};

static const CourseConditions offset_course = {
    .seed = 67891u, .start_dx_m = -0.006, .start_dy_m = -0.006, .start_yaw_error_rad = 0.0045,
    .true_travel_scale = 0.9947, .gyro_scale = 1.00082, .gyro_bias_rad_s = 0.000155,
    .outage_start_ms = 5000u, .outage_end_ms = 5250u,
};

static const CourseConditions delayed_outage_course = {
    .seed = 46829u, .start_dx_m = 0.006, .start_dy_m = -0.006, .start_yaw_error_rad = -0.0045,
    .true_travel_scale = 1.0053, .gyro_scale = 0.99918, .gyro_bias_rad_s = -0.000155,
    .outage_start_ms = 17200u, .outage_end_ms = 17620u,
};

static const CourseConditions wheel_slip_course = {
    .seed = 67891u, .start_dx_m = -0.006, .start_dy_m = -0.006, .start_yaw_error_rad = 0.0045,
    .true_travel_scale = 0.9947, .gyro_scale = 1.00082, .gyro_bias_rad_s = 0.000155,
    .changing_wheel_error = 0.0012, .side_slip = 0.0010,
    .outage_start_ms = 5000u, .outage_end_ms = 5250u,
};

static const CourseConditions narrow_trigger_course = {
    .seed = 67891u, .start_dx_m = -0.006, .start_dy_m = -0.006, .start_yaw_error_rad = 0.0045,
    .true_travel_scale = 0.9947, .gyro_scale = 1.00082, .gyro_bias_rad_s = 0.000155,
    .changing_wheel_error = 0.0012, .side_slip = 0.0010,
    .trigger_radius_m = 0.05, .trigger_ticks = 7,
    .outage_start_ms = 5000u, .outage_end_ms = 5250u,
};

static const CourseConditions narrow_trigger_head_course = {
    .seed = 67891u, .start_dx_m = -0.006, .start_dy_m = -0.006, .start_yaw_error_rad = 0.0045,
    .true_travel_scale = 0.9947, .gyro_scale = 1.00082, .gyro_bias_rad_s = 0.000155,
    .changing_wheel_error = 0.0012, .side_slip = 0.0010,
    .trigger_radius_m = 0.05, .trigger_ticks = 7, .head_swing_deg = 10.0,
    .outage_start_ms = 5000u, .outage_end_ms = 5250u,
};

static bool beacon_crossed(double distance_m, double radius_m, unsigned required_ticks, unsigned *ticks)
{
    *ticks = distance_m <= radius_m ? *ticks + 1u : 0u;
    if (*ticks < required_ticks) return false;
    *ticks = 0u;
    return true;
}

#ifdef TEST_SWEEP_UART_PHASE
#ifndef TEST_SWEEP_UART_MS
#define TEST_SWEEP_UART_MS 2
#endif
_Static_assert(TEST_SWEEP_UART_MS > TEST_SWEEP_UART_JITTER &&
               TEST_SWEEP_UART_MS + TEST_SWEEP_UART_JITTER <= 4,
               "One pending frame permits 1..4 ms transport");
/* Use actual acquisition blocks. A switch can split the window between
 * two lamps or between light and darkness. A pending byte stream is
 * committed at its final byte, before any control tick at that time. */
_Static_assert(BEACON_SAMPLE_HZ == 160000 && BEACON_BLOCK_SAMPLES == 160 && BEACON_BLOCKS == 4,
               "UART timing assumes four 1 ms blocks");
typedef struct {
    HeadByteStream stream;
    OpticalStats stats;
    uint8_t bytes[HEAD_FRAME_SIZE];
    unsigned block;
    uint32_t arrival, last_rx;
#ifdef TEST_FINISH_BATCH
    uint32_t window_end, delivered_end;
    bool delivered_transition, queued_transition;
#endif
    size_t first_lamp;
    bool transition, through_shell;
    double previous_head_yaw;
    double background[16];
} OpticalClock;

static void optical_arrival(OpticalClock *clock, BodyMission *mission, uint32_t ms,
                            uint32_t outage_start, uint32_t outage_end, unsigned *relock)
{
    if (clock->arrival != ms) return;
    clock->arrival = 0;
    if (ms >= outage_start && ms < outage_end) {
        ++clock->stats.dropped;
        return;
    }
    const uint8_t *frame = NULL;
    for (unsigned i = 0; i < HEAD_FRAME_SIZE; ++i) {
        frame = head_stream_push(&clock->stream, clock->bytes[i]);
        assert((frame != NULL) == (i + 1 == HEAD_FRAME_SIZE));
    }
    assert(body_mission_receive(mission, frame, HEAD_FRAME_SIZE, ms));
    if (clock->last_rx) {
        const uint32_t gap = ms - clock->last_rx;
        assert(gap >= HEAD_LOCK_MIN_INTERVAL_MS);
        if (gap > clock->stats.max_gap) clock->stats.max_gap = gap;
    }
#ifdef TEST_FINISH_BATCH
    clock->delivered_end = clock->window_end;
    clock->delivered_transition = clock->queued_transition;
#endif
    clock->last_rx = ms;
    ++clock->stats.delivered;
    if (ms >= outage_end) {
        if (!mission->received.detected || mission->received.quality < HEAD_MIN_QUALITY) *relock = 0;
        else if (*relock < HEAD_LOCK_FRAMES) ++*relock;
    }
}

static void optical_block(OpticalClock *clock, size_t lamp, double bearing, double amplitude,
                          unsigned mask, const double *response)
{
    if (clock->block == 0) {
        clock->first_lamp = lamp;
        clock->transition = clock->through_shell = false;
    }
    clock->transition |= lamp != clock->first_lamp;
#ifdef TEST_STREAM_REASONS
    double signal[8] = {0};
    model_peak = model_neighbor = 0;
#endif
    /* Both model frequencies complete whole cycles in 1 ms. Use a fixed
     * carrier phase per emitter, including the existing channel offsets. */
#if defined(TEST_SCAN_STEP_NS) || defined(TEST_BENCH160_STEP_NS)
    /* One trigger starts eight conversions. Both optical waveforms are
     * sampled at the same channel instant. Cache the five emitter phases. */
#ifdef TEST_BENCH160_STEP_NS
    _Static_assert(BEACON_SAMPLE_HZ == 160000 && BEACON_BLOCK_SAMPLES == 160, "Check 160k timing");
    enum { period = 16 };
#elif defined(TEST_STREAM_STAGGER)
    enum { period = 600 };
#else
    enum { period = 15 };
#endif
    static double carrier[5][8][period], background[8][period];
    static bool initialized;
    if (!initialized) {
        for (unsigned c = 0; c < 8; ++c) {
            for (unsigned j = 0; j < period; ++j) {
#ifdef TEST_BENCH160_STEP_NS
                double t = j / 160000.0 + c * TEST_BENCH160_STEP_NS * 1e-9;
#else
                double t = j / 150000.0 + c * TEST_SCAN_STEP_NS * 1e-9;
#endif
#ifdef TEST_STREAM_STAGGER
                t += scan_shift(j)/12000000.0;
#endif
                background[c][j] = cos(2*PI*10000*t);
                for (unsigned k = 0; k < 5; ++k)
                    carrier[k][c][j] = cos(k*.813 + 2*PI*40000*t);
            }
        }
        initialized = true;
    }
    assert(lamp == SIZE_MAX || lamp < 5);
    const size_t emitter = lamp == SIZE_MAX ? 0 : lamp;
#else
    const double phase = lamp == SIZE_MAX ? 0.0 : (double)lamp * 0.813;
#ifdef TEST_RATE150
    double carrier[15], background[15];
    for (unsigned j = 0; j < 15; ++j) {
        carrier[j] = cos(phase + 8*PI*j/15);
        background[j] = course_background * cos(2*PI*j/15);
    }
#else
    const double c = cos(phase), s = sin(phase);
    const double carrier[4] = {c, -s, -c, s};
#endif
#endif
    for (unsigned ch = 0; ch < BEACON_CHANNELS; ++ch) {
        const double gain = response ? response[ch] : fmax(0.0, cos(bearing - calibration.channels[ch].azimuth_rad));
        double magnitude = amplitude * gain;
#ifdef TEST_SWEEP_SHELL_RETENTION
        if (mask & (1u << ch)) {
            clock->through_shell |= gain > 0.000001;
            magnitude *= TEST_SWEEP_SHELL_RETENTION;
        }
#else
        (void)mask;
#endif
#ifdef TEST_RATE150
#ifdef TEST_STREAM_REASONS
        signal[ch] = magnitude;
        model_peak = fmax(model_peak, magnitude);
#endif
        for (unsigned i = 0; i < 150; ++i) {
            noise_state = 1664525u * noise_state + 1013904223u;
            const double noise = (double)((noise_state >> 24) & 15u) - 7.0;
#ifdef TEST_SCAN_STEP_NS
            const size_t index_t = (clock->block*150 + i) % period;
            const double adc = 2048.0 + magnitude * carrier[emitter][ch][index_t] +
                               course_background * background[ch][index_t] + noise;
#else
            const double adc = 2048.0 + magnitude * carrier[(i + ch) % 15u] + background[i % 15u] + noise;
#endif
            optical150[(clock->block*150 + i)*8 + ch] =
                adc <= 0 ? 0 : adc >= 4095.0 ? 4095 : (uint16_t)(adc + 0.5);
        }
#else
        uint16_t *output = &samples[ch][clock->block * BEACON_BLOCK_SAMPLES];
        for (unsigned i = 0; i < BEACON_BLOCK_SAMPLES; ++i) {
            noise_state = 1664525u * noise_state + 1013904223u;
            const double noise = (double)((noise_state >> 24) & 15u) - 7.0;
#ifdef TEST_BENCH160_STEP_NS
            const double adc = 2048.0 + magnitude * carrier[emitter][ch][i%period] +
                               course_background * background[ch][i%period] + noise;
#else
            const double adc = 2048.0 + magnitude * carrier[(i + ch) % 4u] + clock->background[i % 16u] + noise;
#endif
            output[i] = adc <= 0 ? 0 : adc >= 4095.0 ? 4095 : (uint16_t)(adc + 0.5);
        }
#endif
    }
#ifdef TEST_STREAM_REASONS
    for (unsigned ch = 0; ch < 8; ++ch)
        model_neighbor = fmax(model_neighbor, fmin(signal[ch],signal[(ch+1u)%8u]));
#endif
    ++clock->block;
}

#ifdef TEST_SWEEP_SHELL_RETENTION
static double base_pitch(double ms)
{
    return (TEST_SWEEP_HEAD_PITCH_DEG + TEST_SWEEP_WAVE_DEG *
            sin(2.0 * PI * TEST_SWEEP_WAVE_HZ * ms / 1000.0)) * PI / 180.0;
}

static double level_step(double previous, unsigned ms)
{
#ifdef TEST_SWEEP_LEVEL_MS
    const double tau = TEST_SWEEP_LEVEL_MS;
    const double gain = tau > 0.0 ? -expm1(-5.0 / tau) : 1.0;
#ifdef TEST_SWEEP_WEDGE_DEG
    /* A wedge sits above the joint. Keep its static pitch when leveling. */
    const double target = TEST_SWEEP_WEDGE_DEG * PI / 180.0 - base_pitch(ms);
    return previous + gain * (target - previous);
#else
    return previous + gain * (-base_pitch(ms) - previous);
#endif
#else
    (void)ms;
    return previous;
#endif
}
#endif

#ifdef TEST_FIXED_POSES
/* Replay the same head motion at each pose without closing the drive loop.
 * Allow 2 s for settling, then collect 1 s (two cycles at 2 Hz). */
static void fixed_pose_grid(void)
{
#ifdef TEST_RATE150
    /* For the below_threshold diagnostic only. Detector uses its own gates. */
    calibration.min_amplitude_counts = 73.0f/32.0f;
#endif
    static const unsigned ranges[] = {50, 75, 100, 125, 150, 175, 200, 225, 250, 275,
                                      300, 325, 350, 375, 400, 450, 500, 600, 800, 1000};
    puts("distance_mm,bearing_deg,windows,no_direct,below_threshold,missed,wrong,accurate,max_miss_ms,max_unusable_ms");
    for (size_t j = 0; j < sizeof ranges / sizeof ranges[0]; ++j) {
        const double distance = ranges[j] / 1000.0;
        const double amplitude = 350.0 / (1.0 + 0.25 * distance);
        for (unsigned a = 0; a < 32; ++a) {
            const double bearing = a * PI / 16.0;
            OpticalClock clock = {0};
            for (unsigned i = 0; i < 16; ++i) clock.background[i] = course_background * cos(PI * i / 8.0);
            noise_state = 67891u + (uint32_t)j * 32u + a;
            unsigned dark = 0, weak = 0, missed = 0, wrong = 0, accurate = 0;
            unsigned gap = 0, longest = 0, unusable = 0, worst = 0;
#ifdef TEST_SWEEP_WEDGE_DEG
            double correction = TEST_SWEEP_WEDGE_DEG * PI / 180.0;
#else
            double correction = 0.0;
#endif
            bool direct = false, enough = false;
            for (unsigned t = 5; t <= 3000; t += 5) {
                const double last = correction;
                correction = level_step(last, t);
                if (t <= 2000) continue;
                for (unsigned k = 0; k < 5; ++k) {
                    const double pitch = base_pitch(t - 4.5 + k);
                    double response[BEACON_CHANNELS];
                    const unsigned mask = shell_crossing_mask(distance * cos(bearing), distance * sin(bearing),
                        pitch, last + (k + 0.5) / 5.0 * (correction - last), response);
                    for (unsigned ch = 0; ch < BEACON_CHANNELS; ++ch) {
                        const bool crosses = (mask & (1u << ch)) != 0;
                        direct |= !crosses && response[ch] > 0.0;
                        enough |= amplitude * response[ch] * (crosses ? TEST_SWEEP_SHELL_RETENTION : 1.0)
                                  >= calibration.min_amplitude_counts;
                    }
                    optical_block(&clock, a % 5u, bearing, amplitude, mask, response);
                    if (clock.block != BEACON_BLOCKS) continue;
                    clock.block = 0;
                    dark += !direct;
                    weak += !enough;
                    direct = enough = false;
                    const BeaconObservation obs = optical_observe();
                    const bool seen = obs.detected && lroundf(obs.directionality * 100.0f) >= HEAD_MIN_QUALITY;
                    const bool valid = seen && fabs(remainder(obs.bearing_rad - bearing, 2.0 * PI)) <= PI / 8.0;
                    missed += !seen;
                    wrong += seen && !valid;
                    accurate += valid;
                    gap = seen ? 0 : gap + 4;
                    unusable = valid ? 0 : unusable + 4;
                    if (gap > longest) longest = gap;
                    if (unusable > worst) worst = unusable;
                }
            }
            assert(missed + wrong + accurate == 250);
            printf("%u,%.2f,250,%u,%u,%u,%u,%u,%u,%u\n", ranges[j], a * 11.25,
                   dark, weak, missed, wrong, accurate, longest, worst);
        }
    }
}
#endif
#endif

static CourseResult run_course_with_head_error(const Point *beacons, size_t count, double heading,
                                               CourseModel model, double peak_head_deg,
                                               const CourseConditions *conditions, const FieldLimit *field,
                                               float pursuit_mps)
{
    TestDrive drive = {0};
    const DriveOutputs outputs = test_outputs(&drive);
    DriveControl ideal;
    WheelDriveConfig course_wheels = wheel_config;
    course_wheels.reverse_timeout_ms = conditions->reverse_timeout_ms;
    WheelPlant plant = {.supply = 1.0, .config = &course_wheels, .coast_mps2 = conditions->wheel_coast_mps2};
    BodyNavigation nav;
    BodyInputs inputs = healthy_inputs();
    const FieldPose start = conditions->surveyed_start ? *conditions->surveyed_start : (FieldPose){
        .x_m = 0.65f, .y_m = 0.65f, .heading_rad = (float)heading,
        .position_error_m = 0.01f, .heading_error_rad = 0.005f};
    Point ball = {0.65, 0.65};
    if (conditions->surveyed_start) {
        ball = (Point){start.x_m, start.y_m};
    }
    const bool with_wheels = model != COURSE_IDEAL;
    const bool with_navigation = model >= COURSE_NAVIGATION;
    if (with_navigation) {
        const WheelBoard board = {&plant, plant_gate, plant_effort, plant_heartbeat};
        NavigationConfig config = {.field = *field, .odometry = test_odometry,
            .head_timing = {.use_history = true, .head_to_body_yaw_rad = HEAD_CONFIG_RAD,
                .transport_ms = 10u, .transport_uncertainty_ms = 5u},
            .approach = {.no_range_mps = pursuit_mps, .crossing_mps = BODY_CROSSING_SPEED_MPS},
            .interior_arc = conditions->interior_arc};
#ifdef TEST_SWEEP_UART_PHASE
        config.head_timing.transport_ms = TEST_SWEEP_UART_MS;
        config.head_timing.transport_uncertainty_ms = TEST_SWEEP_UART_JITTER;
#endif
#ifdef TEST_SWEEP_PRESERVE_LOCK_ON_OVERSPEED
        config.preserve_lock_on_overspeed = true;
#endif
        if (model != COURSE_ODOMETRY_LIMIT) {
            /* Candidate bounds for the modeled course. Verify with surveyed
             * trajectories before applying them to a physical vehicle. */
            config.odometry.gyro_rate_error_rad_s = 0.0002f;
            config.odometry.gyro_scale_error = 0.001f;
            config.odometry.distance_error_per_m = 0.008f;
            config.odometry.residual_drift_mps = 0.0005f;
        }
        /* Keep injected sensor errors unchanged. Compare uncertainty estimates
         * that still exceed the synthetic scale and bias errors. */
        const bool constant_scale = model >= COURSE_CONSTANT_GYRO_SCALE;
        const bool edge_bounds = model == COURSE_EDGE_DYNAMICS || constant_scale;
        const bool combined_bounds = model == COURSE_COMBINED_BOUNDS || edge_bounds;
        if (model == COURSE_GYRO_BOUNDS || combined_bounds) {
            config.odometry.gyro_rate_error_rad_s = 0.00016f;
            config.odometry.gyro_scale_error = 0.00085f;
        }
        if (model == COURSE_WHEEL_BOUNDS || combined_bounds) {
            config.odometry.distance_error_per_m = 0.0056f;
        }
        if (model == COURSE_DIRECTIONAL_STOP || edge_bounds) {
            config.stop_direction_deviation_rad = 0.30f;
        }
        if (model == COURSE_LATERAL_ERROR || edge_bounds) {
            config.odometry.lateral_error_per_m = 0.002f;
        }
        config.odometry.constant_gyro_scale = constant_scale;
        if (model >= COURSE_CONSTANT_WHEEL_SCALE) {
            config.odometry.constant_wheel_scale_error = 0.0056f;
            config.odometry.distance_error_per_m = 0.0025f;
        }
        config.odometry.bound_gyro_rate_by_displacement = model == COURSE_RATE_INTEGRAL;
        const WheelEncoders baseline = plant_step(&plant, 0);
        const TimedImu imu = test_imu(0, 0.0f);
        if (!navigation_init(&nav, &config, &start, &course_wheels, &board, &baseline, &imu, SESSION, 0)) {
            if (conditions->surveyed_start) {
                return (CourseResult){.outcome = COURSE_POSITION_LIMIT, .final_mode = BODY_WAIT_START,
                                      .position_error_m = start.position_error_m, .handover_blackout_start_ms = UINT32_MAX};
            }
            assert(false);
        }
        ball.x += conditions->start_dx_m;
        ball.y += conditions->start_dy_m;
        heading += conditions->start_yaw_error_rad;
    } else if (with_wheels) {
        plant_init(&plant, &wheel_config, 0, SESSION);
    } else {
        drive_control_init(&ideal, &outputs, SESSION, 0);
        assert(!drive_control_tick(&ideal, &inputs, 0).drive_enabled);
    }
    DriveControl *control = with_navigation ? &nav.wheels.drive : (with_wheels ? &plant.control.drive : &ideal);
    uint16_t sequence = 0;
    size_t active = 0;
    uint32_t lamp_visible_ms = 1000u;
    uint32_t lamp_extinguished_ms = 0u;
    unsigned inside_ticks = 0;
    uint32_t completion = 0;
    unsigned outage_hold_ticks = 0;
    unsigned relock_frames = 0;
    uint32_t outage_start = conditions->handover_switch ? UINT32_MAX : conditions->outage_start_ms;
    uint32_t outage_end = conditions->handover_switch ? UINT32_MAX : conditions->outage_end_ms;
    uint32_t handover_gate_off = UINT32_MAX, handover_resume = UINT32_MAX;
    unsigned additional_hold_ticks = 0;
    unsigned mixed_windows = 0, mixed_false_detections = 0;
    unsigned shell_windows = 0, shell_no_detection = 0, shell_bad_bearing = 0, max_missed_frames = 0;
    unsigned target_observations = 0, target_unusable_observations = 0, target_max_inside_ticks = 0;
#ifdef TEST_SWEEP_UART_PHASE
    OpticalClock optical = {.previous_head_yaw = heading + HEAD_MOUNT_RAD};
#ifdef TEST_WEAK_GUARD
    WeakHistory history={0};
#endif
    for (unsigned i = 0; i < 16; ++i) optical.background[i] = course_background * cos(PI * i / 8.0);
#else
    uint32_t deliver_at = 0;
    uint8_t pending[HEAD_FRAME_SIZE];
#endif
    double previous_yaw = 0.0;
    double relative_head_rad = 0.0;
    const double head_limit = fmax(peak_head_deg, conditions->head_swing_deg) * (PI / 180.0);
#ifdef TEST_CROSSING_M
    const double trigger_radius = TEST_CROSSING_M;
#else
    const double trigger_radius = conditions->trigger_radius_m > 0.0 ? conditions->trigger_radius_m : 0.08;
#endif
#ifdef TEST_DWELL_TICKS
    const unsigned trigger_ticks = TEST_DWELL_TICKS;
#else
    const unsigned trigger_ticks = conditions->trigger_ticks > 0 ? conditions->trigger_ticks : 1u;
#endif
    unsigned moving_ticks = 0;
    uint32_t uncertainty_stop = 0;
    size_t triggers_before_stop = 0;
    const bool check_coast = conditions->wheel_coast_mps2 > 0.0;
    const double required_clearance_m = (double)field->footprint_m + (double)field->position_margin_m;
    double min_clearance_m = fmin(fmin(ball.x, (double)field->width_m - ball.x),
                                  fmin(ball.y, (double)field->length_m - ball.y));
    double outage_travel_m = 0.0, finish_travel_m = 0.0;
    double closest_target_distance_m = INFINITY;
    uint32_t wheel_fault_at = 0u;
#ifdef TEST_SWEEP_SWITCH_SPLICE
    uint32_t mixed_switch_ms = UINT32_MAX;
#endif
    BodyCommand command = {0};
#ifdef TEST_SWEEP_SHELL_RETENTION
    unsigned consecutive_misses = 0u;
#ifdef TEST_SWEEP_WEDGE_DEG
    double correction = TEST_SWEEP_WEDGE_DEG * PI / 180.0;
#else
    double correction = 0.0;
#endif
#endif
    for (uint32_t t = 5; t < 125000 || (check_coast && (completion != 0 || wheel_fault_at != 0) && t < 145000u);
         t += 5) {
#ifdef TEST_SWEEP_SHELL_RETENTION
#if defined(TEST_SWEEP_UART_PHASE)
        const double previous_correction = correction;
        correction = level_step(previous_correction, t);
#else
        const double pitch = (TEST_SWEEP_HEAD_PITCH_DEG +
                              TEST_SWEEP_WAVE_DEG * sin(2.0 * PI * TEST_SWEEP_WAVE_HZ * t / 1000.0)) * PI / 180.0;
#ifdef TEST_SWEEP_LEVEL_MS
        const double tau_ms = TEST_SWEEP_LEVEL_MS;
        const double gain = tau_ms > 0.0 ? -expm1(-5.0 / tau_ms) : 1.0;
        correction += gain * (-pitch - correction);
#endif
#endif
#endif
        const Point last_ball = ball;
        const bool last_gate = plant.gate;
        WheelEncoders sample = {0};
        if (with_wheels) {
            plant.supply = t >= 12000 && t < 20000 ? 0.75 : 1.0;
            sample = plant_step(&plant, t);
        }
        const double yaw = with_wheels ? (plant.velocity[WHEEL_RIGHT] - plant.velocity[WHEEL_LEFT]) /
                                         (2.0 * wheel_config.yaw_arm_m) : drive.yaw;
        const double speed = with_wheels ? (plant.velocity[WHEEL_RIGHT] + plant.velocity[WHEEL_LEFT]) /
                                            (2.0 * wheel_config.forward_scale) : drive.speed;
        const bool wheels_stopped = plant.velocity[WHEEL_LEFT] == 0.0 && plant.velocity[WHEEL_RIGHT] == 0.0;
        if (with_navigation) {
            const double turn = (previous_yaw + yaw) * 0.0025;
            /* Encoders measure the inner wheels. Allow a systematic difference
             * between their travel and the ball centre's ground travel. */
            const double travel = speed * 0.005 * conditions->true_travel_scale;
            ball.x += travel * cos(heading + 0.5 * turn);
            ball.y += travel * sin(heading + 0.5 * turn);
            if (conditions->changing_wheel_error > 0.0) {
                const double angle = heading + 0.5 * turn;
                const double along = speed * 0.005 * conditions->changing_wheel_error * sin(t * 0.031);
                const double lateral = fabs(speed) * 0.005 * conditions->side_slip * cos(t * 0.023);
                ball.x += along * cos(angle) - lateral * sin(angle);
                ball.y += along * sin(angle) + lateral * cos(angle);
            }
            heading += turn;
            previous_yaw = yaw;
            /* Model settling lag during yaw and a short pulse after a seam
             * crossing. Neither effect is observable by the body IMU. */
            const double lag = fmax(-head_limit, fmin(head_limit, -0.18 * yaw));
            relative_head_rad += (lag - relative_head_rad) * 0.05;
            moving_ticks += fabs(speed) > 0.08 ? 1u : 0u;
        }
        const bool outage = t >= outage_start && t < outage_end;
        if (check_coast) {
            const double travel = hypot(ball.x - last_ball.x, ball.y - last_ball.y);
            if (completion != 0) finish_travel_m += travel;
            if (outage && !last_gate) outage_travel_m += travel;
            const double clearance = fmin(fmin(ball.x, (double)field->width_m - ball.x),
                                          fmin(ball.y, (double)field->length_m - ball.y));
            min_clearance_m = fmin(min_clearance_m, clearance);
            if (min_clearance_m <= required_clearance_m) {
                return (CourseResult){.time_ms = t, .triggers = active, .outcome = COURSE_CLEARANCE_BREACH,
#ifdef TEST_SWEEP_UART_PHASE
                    .optical = optical.stats,
#endif
                    .final_mode = command.mode, .min_clearance_m = min_clearance_m,
                    .outage_travel_m = outage_travel_m, .finish_travel_m = finish_travel_m,
                    .handover_blackout_start_ms = outage_start, .handover_gate_off_delay_ms = handover_gate_off,
                    .handover_resume_delay_ms = handover_resume,
                    .wheel_fault = nav.wheels.fault, .mixed_windows = mixed_windows,
                    .mixed_false_detections = mixed_false_detections,
                        .shell_windows = shell_windows, .shell_no_detection = shell_no_detection,
                        .shell_bad_bearing = shell_bad_bearing, .max_missed_frames = max_missed_frames};
            }
        }
#ifdef TEST_SWEEP_UART_PHASE
        const unsigned seam_phase = moving_ticks % 400u;
        const double seam = moving_ticks >= 400u && seam_phase < 16u ? 1.0 - (double)seam_phase / 16.0 : 0.0;
        const double head_yaw = heading + HEAD_MOUNT_RAD + relative_head_rad * (1.0 - seam) +
                                (moving_ticks / 400u % 2u ? -1.0 : 1.0) * seam * head_limit;
        const unsigned before = optical.stats.delivered;
        for (uint32_t ms = t - 4u; ms <= t; ++ms) {
            optical_arrival(&optical, &control->mission, ms, outage_start, outage_end, &relock_frames);
            if (ms <= HEAD_BOOT_QUIET_MS + TEST_SWEEP_UART_PHASE) continue;
            const double fraction = ((double)(ms - (t - 5u)) - 0.5) / 5.0;
            const bool lit = ms > lamp_visible_ms && active < count;
            double bearing = 0.0, amplitude = 0.0;
            unsigned mask = 0;
#ifdef TEST_SWEEP_HALF_ANGLE
            double response[BEACON_CHANNELS] = {0};
#else
            double *response = NULL;
#endif
            if (lit) {
                const double dx = beacons[active].x - (last_ball.x + fraction * (ball.x - last_ball.x));
                const double dy = beacons[active].y - (last_ball.y + fraction * (ball.y - last_ball.y));
                const double distance = hypot(dx, dy);
                bearing = atan2(dy, dx) - (optical.previous_head_yaw + fraction * (head_yaw - optical.previous_head_yaw));
                amplitude = 350.0 / (1.0 + 0.25 * distance);
#ifdef TEST_SWEEP_SHELL_RETENTION
                const double block_pitch = base_pitch((double)ms - 0.5);
                const double block_correction = previous_correction + fraction * (correction - previous_correction);
                mask = shell_crossing_mask(distance * cos(bearing), distance * sin(bearing),
                                           block_pitch, block_correction, response);
#endif
            }
            optical_block(&optical, lit ? active : SIZE_MAX, bearing, amplitude, mask, response);
            if (optical.block != BEACON_BLOCKS) continue;
            optical.block = 0;
#ifdef TEST_WEAK_GUARD
            const BeaconObservation target = weak_guard(&history,optical_observe(),TEST_WEAK_GUARD);
#else
            const BeaconObservation target = optical_observe();
#endif
            const bool usable = target.detected && lroundf(target.directionality * 100.0f) >= HEAD_MIN_QUALITY;
            const bool wrong = usable && (!lit || fabs(remainder((double)target.bearing_rad - bearing, 2.0 * PI)) > PI / 8.0);
#ifdef TEST_STREAM_REASONS
            if (lit) {
                const double dx = beacons[active].x - (last_ball.x + fraction * (ball.x - last_ball.x));
                const double dy = beacons[active].y - (last_ball.y + fraction * (ball.y - last_ball.y));
                if (hypot(dx,dy) <= .3)
                    fprintf(stderr, "%.0f,%.0f,%u,%zu,%.3f,%.3f,%.3f,%.3f,%.3f,%s,%u,%u,%u\n",
                            (double)field->width_m, (double)field->length_m, ms, active, 1000*hypot(dx,dy),
                            remainder(bearing,2*PI)*180/PI, base_pitch((double)ms-.5)*180/PI,
                            model_peak, model_neighbor, stream150_reason, (unsigned)wrong,
                            (unsigned)optical.transition, (unsigned)command.drive_enabled);
            }
#endif
#ifdef TEST_BEARING_ERRORS
            if (wrong) {
                const double dx = lit ? beacons[active].x - (last_ball.x + fraction * (ball.x - last_ball.x)) : 0;
                const double dy = lit ? beacons[active].y - (last_ball.y + fraction * (ball.y - last_ball.y)) : 0;
                fprintf(stderr, "error,%.2f,%.2f,%u,%zu,%u,%u,%u,%.4f,%.2f,%.2f,%.2f,%.3f,%.5f\n",
                        (double)field->width_m, (double)field->length_m, ms, active, (unsigned)lit, (unsigned)optical.transition,
                        (unsigned)command.drive_enabled, lit ? hypot(dx, dy) : -1.0,
                        remainder(bearing, 2.0 * PI) * 180.0 / PI, target.bearing_rad * 180.0 / PI,
                        (double)target.peak_counts, (double)target.directionality, hypot(ball.x - last_ball.x,
                        ball.y - last_ball.y) / .005);
            }
#endif
            if (optical.transition) {
                ++optical.stats.crossings;
                optical.stats.stale_bearings += wrong ? 1u : 0u;
            }
            if (lit) {
                ++target_observations;
                if (!usable) ++target_unusable_observations;
            }
#ifdef TEST_SWEEP_SHELL_RETENTION
            consecutive_misses = lit && !usable ? consecutive_misses + 1u : 0u;
            if (consecutive_misses > max_missed_frames) max_missed_frames = consecutive_misses;
            if (lit && optical.through_shell) {
                ++shell_windows;
                if (!usable) ++shell_no_detection;
                else if (wrong) ++shell_bad_bearing;
            }
#endif
            assert(optical.arrival == 0);
            assert(observation_encode(&target, SESSION, ++sequence, 2u, optical.bytes));
            const unsigned offsets[] = {0u, 1u, 2u, 1u};
#ifdef TEST_FINISH_BATCH
            optical.window_end = ms;
            optical.queued_transition = optical.transition;
#endif
            optical.arrival = ms + TEST_SWEEP_UART_MS;
            if (TEST_SWEEP_UART_JITTER) optical.arrival = optical.arrival - 1u + offsets[optical.stats.windows % 4u];
            ++optical.stats.windows;
        }
        optical.previous_head_yaw = head_yaw;
        assert(optical.stats.delivered - before <= 2u);
        if (optical.stats.delivered - before == 2u) ++optical.stats.double_ticks;
        assert(optical.stats.windows == optical.stats.delivered + optical.stats.dropped +
               (optical.arrival != 0 ? 1u : 0u));
#else
#ifdef TEST_SWEEP_SHELL_RETENTION
        if (outage || t < lamp_visible_ms || active >= count) consecutive_misses = 0u;
#endif
        if (t % 20 == 0 && outage && conditions->handover_switch) {
            /* The head continues sampling while the radio drops its frames. */
            ++sequence;
        }
        if (t % 20 == 0 && !outage) {
            const unsigned seam_phase = moving_ticks % 400u;
            const double seam = moving_ticks >= 400u && seam_phase < 16u
                ? 1.0 - (double)seam_phase / 16.0 : 0.0;
            const double head_error = relative_head_rad * (1.0 - seam) +
                                      (moving_ticks / 400u % 2u ? -1.0 : 1.0) * seam * head_limit;
            const double head_yaw = heading + HEAD_MOUNT_RAD + head_error;
            double bearing = 0.0;
            double amplitude = 0.0;
            unsigned shell_mask = 0u;
#ifdef TEST_SWEEP_HALF_ANGLE
            double response[BEACON_CHANNELS] = {0};
#else
            double *response = NULL;
#endif
            if (t >= lamp_visible_ms && active < count) {
                const double dx = beacons[active].x - ball.x;
                const double dy = beacons[active].y - ball.y;
                const double distance = hypot(dx, dy);
                bearing = atan2(dy, dx) - head_yaw;
                amplitude = 350.0 / (1.0 + 0.25 * distance);
#ifdef TEST_SWEEP_SHELL_RETENTION
                shell_mask = shell_crossing_mask(distance * cos(bearing), distance * sin(bearing),
                                                 pitch, correction, response);
#endif
            }
            synthesize_channels(bearing, 40000.0, amplitude, (double)t * 0.813, course_background, false,
                                shell_mask, response);
            BeaconObservation target = observe();
#ifdef TEST_SWEEP_SHELL_RETENTION
            const bool missed = !target.detected || lroundf(target.directionality * 100.0f) < HEAD_MIN_QUALITY;
            consecutive_misses = missed && t >= lamp_visible_ms && active < count ? consecutive_misses + 1u : 0u;
            if (consecutive_misses > max_missed_frames) max_missed_frames = consecutive_misses;
            /* Count only sightlines used by a front-facing channel in the synthetic pattern. */
            bool attenuated = false;
            for (unsigned ch = 0; ch < BEACON_CHANNELS; ++ch) {
#ifdef TEST_SWEEP_HALF_ANGLE
                const double strength = response[ch];
#else
                const double strength = cos(bearing - calibration.channels[ch].azimuth_rad);
#endif
                attenuated |= (shell_mask & (1u << ch)) != 0u && strength > 0.000001;
            }
            if (attenuated) {
                ++shell_windows;
                if (missed) {
                    ++shell_no_detection;
                } else if (fabs(remainder((double)target.bearing_rad - bearing, 2.0 * PI)) > PI / 8.0) {
                    ++shell_bad_bearing;
                }
            }
#endif
#ifdef TEST_SWEEP_SWITCH_SPLICE
            /* Substitute a straddling window at the first eligible optical
             * update; the 5 ms plant step cannot resolve fractional overlap. */
            if (active != 0u && active < count && t >= lamp_visible_ms &&
                lamp_visible_ms == lamp_extinguished_ms && mixed_switch_ms != lamp_visible_ms &&
                t - lamp_visible_ms <= 20u) {
                const double dx = beacons[active - 1u].x - ball.x;
                const double dy = beacons[active - 1u].y - ball.y;
                ++mixed_windows;
                mixed_switch_ms = lamp_visible_ms;
                target = observe_lamp_switch(atan2(dy, dx) - head_yaw,
                                             350.0 / (1.0 + 0.25 * hypot(dx, dy)), (double)t * 0.813);
                if (target.detected && fabs(remainder((double)target.bearing_rad - bearing, 2.0 * PI)) > PI / 8.0) {
                    ++mixed_false_detections;
                }
            }
#endif
            if (t >= lamp_visible_ms && active < count) {
                ++target_observations;
                if (!target.detected || lroundf(target.directionality * 100.0f) < HEAD_MIN_QUALITY) {
                    ++target_unusable_observations;
                }
            }
            assert(!deliver_at);
            assert(observation_encode(&target, SESSION, ++sequence, with_navigation ? 0u : 4u, pending));
            if (with_navigation) {
                deliver_at = t + 5u * (1u + sequence % 3u);
            } else {
                assert(body_mission_receive(&control->mission, pending, sizeof pending, t));
            }
        }
        if (deliver_at == t) {
            assert(body_mission_receive(&control->mission, pending, sizeof pending, t));
            deliver_at = 0;
            if (t >= outage_end) {
                const HeadFrame *rx = &control->mission.received;
                if (!rx->detected || rx->quality < HEAD_MIN_QUALITY) {
                    relock_frames = 0;
                } else if (relock_frames < HEAD_LOCK_FRAMES) {
                    ++relock_frames;
                }
            }
        }
#endif
        inputs.start_permitted = t >= 30;
        if (with_navigation) {
            const TimedImu imu = test_imu(t, (float)(yaw * conditions->gyro_scale + conditions->gyro_bias_rad_s));
            command = navigation_tick(&nav, &inputs, &sample, &imu, t);
            if (nav.odometry.status == ODOM_ERROR_LIMIT && !inputs.stop_requested && command.mode != BODY_FAULT) {
                if (uncertainty_stop == 0u) {
                    uncertainty_stop = t;
                    triggers_before_stop = active;
                }
                assert(command.mode == BODY_HOLD && !command.drive_enabled && !plant.gate);
                assert(plant.effort[WHEEL_LEFT] == 0.0f && plant.effort[WHEEL_RIGHT] == 0.0f);
                if (completion == 0 && t - uncertainty_stop >= 500u && (!check_coast || wheels_stopped)) {
                    assert((conditions->handover_switch || outage_hold_ticks >= 30u) && triggers_before_stop < count);
                    return (CourseResult){.time_ms = uncertainty_stop, .triggers = triggers_before_stop,
#ifdef TEST_SWEEP_UART_PHASE
                        .optical = optical.stats,
#endif
                        .outcome = COURSE_POSITION_LIMIT, .final_mode = command.mode,
                        .field_cap_mps = nav.safe_speed_mps,
                        .position_error_m = nav.odometry.pose.position_error_m, .yaw_rate_rad_s = command.yaw_rate_rad_s,
                        .target_distance_m = hypot(ball.x - beacons[active].x, ball.y - beacons[active].y),
                        .handover_blackout_start_ms = outage_start, .handover_gate_off_delay_ms = handover_gate_off,
                        .handover_resume_delay_ms = handover_resume,
                        .mixed_windows = mixed_windows, .mixed_false_detections = mixed_false_detections,
                            .shell_windows = shell_windows, .shell_no_detection = shell_no_detection,
                            .shell_bad_bearing = shell_bad_bearing, .max_missed_frames = max_missed_frames,
                        .min_clearance_m = min_clearance_m, .outage_travel_m = outage_travel_m};
                }
            } else if (!inputs.stop_requested && command.mode != BODY_FAULT) {
                assert(nav.odometry.status == ODOM_VALID);
                assert(nav.odometry.status == ODOM_VALID);
                if (model >= COURSE_CONSTANT_GYRO_SCALE) {
                    assert(fabs(remainder(nav.odometry.pose.heading_rad - heading, 2.0 * PI)) <
                           nav.odometry.pose.heading_error_rad);
                    assert(hypot(nav.odometry.pose.x_m - ball.x, nav.odometry.pose.y_m - ball.y) <
                           nav.odometry.pose.position_error_m);
                }
                assert(fabs(nav.odometry.pose.x_m - ball.x) < nav.odometry.x_error_m);
                assert(fabs(nav.odometry.pose.y_m - ball.y) < nav.odometry.y_error_m);
            }
        } else {
            inputs.head_sample_to_body_now_rad = HEAD_CONFIG_RAD;
            inputs.speed_ceiling_mps = field_speed_limit(field, (float)ball.x, (float)ball.y);
            command = with_wheels ? wheel_drive_tick(&plant.control, &inputs, &sample, t)
                                  : drive_control_tick(control, &inputs, t);
        }
        if (check_coast && command.mode == BODY_FAULT) {
            assert(nav.wheels.fault != WHEEL_FAULT_NONE && !plant.gate && !command.drive_enabled);
            assert(plant.effort[WHEEL_LEFT] == 0.0f && plant.effort[WHEEL_RIGHT] == 0.0f);
            if (wheel_fault_at == 0u) wheel_fault_at = t;
            if (!wheels_stopped) continue;
            return (CourseResult){.time_ms = wheel_fault_at, .triggers = active, .outcome = COURSE_WHEEL_FAULT,
#ifdef TEST_SWEEP_UART_PHASE
                .optical = optical.stats,
#endif
                .final_mode = command.mode, .position_error_m = nav.odometry.pose.position_error_m,
                .min_clearance_m = min_clearance_m, .outage_travel_m = outage_travel_m,
                .handover_blackout_start_ms = outage_start, .handover_gate_off_delay_ms = handover_gate_off,
                .handover_resume_delay_ms = handover_resume,
                .mixed_windows = mixed_windows, .mixed_false_detections = mixed_false_detections,
                    .shell_windows = shell_windows, .shell_no_detection = shell_no_detection,
                    .shell_bad_bearing = shell_bad_bearing, .max_missed_frames = max_missed_frames,
                .finish_travel_m = finish_travel_m, .wheel_fault = nav.wheels.fault,
                .target_distance_m = active < count ? hypot(ball.x - beacons[active].x, ball.y - beacons[active].y) : 0.0};
        }
        assert(command.mode != BODY_FAULT && wheel_fault_at == 0u);
        assert((with_wheels ? plant.gate : drive.gate) == command.drive_enabled);
#ifdef TEST_FINISH_BATCH
        if (completion && t - completion <= 60u) {
            const BodyMission *m = &control->mission;
            fprintf(stderr, "%s,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%.8f\n",
                    trace_layout, trace_order, completion, t-completion, optical.delivered_end,
                    m->received_ms, (unsigned)optical.delivered_transition, (unsigned)m->received.detected,
                    (unsigned)m->received.quality, (unsigned)m->lock_frames,
                    (unsigned)command.drive_enabled, (unsigned)plant.gate, finish_travel_m);
        }
#endif
#ifdef TEST_FINISH_TRACE
        if (completion && t - completion <= 60u) {
            const BodyMission *m = &control->mission;
            fprintf(stderr, "%.0f,%.0f,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%.8f\n",
                    (double)field->width_m, (double)field->length_m, completion, t-completion,
                    optical.stats.stale_bearings, (unsigned)m->received.sequence, m->received_ms,
                    (unsigned)m->received.detected, (unsigned)m->lock_frames, (unsigned)command.drive_enabled,
                    (unsigned)plant.gate, (unsigned)command.mode, finish_travel_m);
        }
#endif
#ifdef TEST_SWEEP_UART_PHASE
        if (command.drive_enabled) {
            const BodyMission *tracking = &control->mission;
            assert(body_mission_head_current(tracking, t) && tracking->lock_frames == HEAD_LOCK_FRAMES);
            assert(tracking->received.detected && tracking->received.quality >= HEAD_MIN_QUALITY);
            const uint32_t age = t - tracking->received_ms + tracking->received.sample_age_ms +
                                 tracking->head_transport_bound_ms;
            if (age > optical.stats.max_age) optical.stats.max_age = age;
            if (!optical.stats.first_drive_ms) optical.stats.first_drive_ms = t;
        }
#endif
        if (t < 1000) {
            assert(!command.drive_enabled);
        }
        /* Allow a 20 ms frame interval and up to 15 ms delivery outside the injected outage. */
        if (active > 0 && active < count && t < lamp_visible_ms && t - lamp_extinguished_ms >= 40u &&
            (t < outage_start || (t >= outage_end && t - outage_end >= 40u))) {
            assert(!command.drive_enabled);
        }
        /* The last frame sampled before a handover can still be in flight. */
        const uint32_t blackout_cutoff_ms = HEAD_LINK_TIMEOUT_MS + (conditions->handover_switch ? 15u : 0u);
        if (outage && t - outage_start >= blackout_cutoff_ms) {
            assert((command.mode == BODY_HOLD || (inputs.stop_requested && command.mode == BODY_STOPPED)) &&
                   !command.drive_enabled);
            assert(!with_navigation || (plant.effort[WHEEL_LEFT] == 0.0f && plant.effort[WHEEL_RIGHT] == 0.0f));
            ++outage_hold_ticks;
        }
        if (with_navigation && t >= outage_end) {
            assert(!command.drive_enabled || relock_frames == HEAD_LOCK_FRAMES);
            assert(!command.drive_enabled || control->mission.lock_frames == HEAD_LOCK_FRAMES);
            /* Packet delivery alone does not restore an optical lock. Field
             * limits and a bearing discontinuity can also require a hold. */
            if (conditions == &nominal_course && t - outage_end <= 85u &&
                control->mission.lock_frames == HEAD_LOCK_FRAMES) assert(command.drive_enabled);
        }
        if (t >= outage_end && t - outage_end > 85u && active < count && command.mode == BODY_HOLD) {
            ++additional_hold_ticks;
        }
        if (conditions->handover_switch) {
            if (outage && !command.drive_enabled && handover_gate_off == UINT32_MAX) {
                handover_gate_off = t - outage_start;
            }
            if (t >= outage_end && command.drive_enabled && handover_resume == UINT32_MAX) {
                assert(control->mission.lock_frames == HEAD_LOCK_FRAMES);
                handover_resume = t - outage_end;
            }
        }
        if (!with_navigation) {
            heading += (with_wheels ? yaw : drive.yaw) * 0.005;
            const double travel = (with_wheels ? speed : drive.speed) * 0.005;
            ball.x += travel * cos(heading);
            ball.y += travel * sin(heading);
        }
        assert(ball.x > required_clearance_m && ball.x < (double)field->width_m - required_clearance_m &&
               ball.y > required_clearance_m && ball.y < (double)field->length_m - required_clearance_m);
        if ((!check_coast || uncertainty_stop == 0) && active < count && t >= lamp_visible_ms) {
            const double distance_m = hypot(ball.x - beacons[active].x, ball.y - beacons[active].y);
#if defined(TEST_APPROACH_TRACE) || defined(TEST_MOUNT_DEG)
            if (distance_m <= .3 && with_navigation) {
                const BodyMission *m = &control->mission;
                const double true_error = remainder(atan2(beacons[active].y - ball.y, beacons[active].x - ball.x)
                                                    - heading, 2.0*PI);
                const double measured = remainder(m->received.bearing_cdeg * PI / 18000.0 +
                                                  nav.head_to_body_now_rad, 2.0*PI);
#ifdef TEST_MOUNT_DEG
                /* Scoring only. The controller never receives the ground truth. */
                if (command.drive_enabled) {
                    const double delta = fabs(remainder(measured - true_error, 2.0*PI)) * 180.0 / PI;
                    assert(delta >= 0.0 && delta <= 180.000001);
                    ++optical.stats.near_drive;
                    optical.stats.near_wrong += delta > 22.5;
                    optical.stats.near_reverse += delta > 90;
                    optical.stats.near_abs_deg += delta;
                    optical.stats.near_peak_deg = fmax(optical.stats.near_peak_deg, delta);
                }
#endif
#ifdef TEST_APPROACH_TRACE
                fprintf(stderr, "%.2f,%.2f,%zu,%u,%.7f,%.5f,%.5f,%.3f,%.3f,%.3f,%u,%u,%u,%u,%u,%u,%.5f,%.5f,%.5f\n",
                        (double)field->width_m, (double)field->length_m, active, t, distance_m, speed, yaw,
                        true_error*180/PI, measured*180/PI, nav.steering_bias_rad*180.0/PI,
                        (unsigned)m->received.detected, (unsigned)m->lock_frames, (unsigned)nav.head_reference_valid,
                        (unsigned)nav.field_overspeed, (unsigned)command.mode, (unsigned)command.drive_enabled,
                        (double)nav.safe_speed_mps, (double)command.speed_mps, (double)command.yaw_rate_rad_s);
#endif
            }
#endif
            closest_target_distance_m = fmin(closest_target_distance_m, distance_m);
            if (beacon_crossed(distance_m, trigger_radius, trigger_ticks, &inside_ticks)) {
                ++active;
                if (active == count) {
                    completion = t;
                } else {
                    lamp_extinguished_ms = t;
                    lamp_visible_ms = t + conditions->lamp_gap_ms[active - 1u];
#ifdef TEST_SWEEP_SHELL_RETENTION
                    consecutive_misses = 0u;
#endif
                    if (active == conditions->handover_switch) {
                        outage_start = t + 5u;
                        outage_end = outage_start + conditions->handover_outage_ms;
                    }
                    closest_target_distance_m = INFINITY;
                    target_observations = 0;
                    target_unusable_observations = 0;
                    target_max_inside_ticks = 0;
                }
            } else if (inside_ticks > target_max_inside_ticks) {
                target_max_inside_ticks = inside_ticks;
            }
        }
        if (completion != 0 && t >= completion + (with_navigation ? 60u : 40u)) {
            assert(model != COURSE_ODOMETRY_LIMIT);
            assert(!command.drive_enabled);
            if (!inputs.stop_requested) {
                assert(command.mode == BODY_HOLD);
                inputs.stop_requested = true;
                const TimedImu imu = test_imu(t, (float)yaw);
                command = with_navigation ? navigation_tick(&nav, &inputs, &sample, &imu, t)
                    : (with_wheels ? wheel_drive_tick(&plant.control, &inputs, &sample, t)
                                   : drive_control_tick(control, &inputs, t));
            }
            assert(command.mode == BODY_STOPPED && !plant.gate);
            if (check_coast && !wheels_stopped) continue;
            assert(conditions->handover_switch || outage_hold_ticks >= 30u);
            return (CourseResult){.time_ms = completion, .triggers = active, .outcome = COURSE_FINISHED,
#ifdef TEST_SWEEP_UART_PHASE
                .optical = optical.stats,
#endif
                .final_mode = command.mode, .position_error_m = with_navigation ? nav.odometry.pose.position_error_m : 0.0f,
                .additional_hold_ticks = additional_hold_ticks, .min_clearance_m = min_clearance_m,
                .outage_travel_m = outage_travel_m, .finish_travel_m = finish_travel_m,
                .finish_settle_ms = t - completion, .handover_blackout_start_ms = outage_start,
                .handover_gate_off_delay_ms = handover_gate_off, .handover_resume_delay_ms = handover_resume,
                .mixed_windows = mixed_windows, .mixed_false_detections = mixed_false_detections,
                    .shell_windows = shell_windows, .shell_no_detection = shell_no_detection,
                    .shell_bad_bearing = shell_bad_bearing, .max_missed_frames = max_missed_frames};
        }
    }
    const bool field_hold = with_navigation && command.mode == BODY_HOLD && nav.head_reference_valid &&
                            nav.odometry.status == ODOM_VALID && !nav.field_overspeed && nav.safe_speed_mps == 0.0f;
    const FieldPose *pose = &nav.odometry.pose;
    const BodyMission *mission = &control->mission;
    return (CourseResult){.time_ms = 125000, .triggers = active,
#ifdef TEST_SWEEP_UART_PHASE
        .optical = optical.stats,
#endif
        .outcome = field_hold ? COURSE_FIELD_HOLD : COURSE_TIMEOUT,
        .final_mode = command.mode, .field_cap_mps = with_navigation ? nav.safe_speed_mps : 0.0f,
        .position_error_m = with_navigation ? nav.odometry.pose.position_error_m : 0.0f,
        .yaw_rate_rad_s = command.yaw_rate_rad_s,
        .additional_hold_ticks = additional_hold_ticks,
        .min_clearance_m = min_clearance_m, .outage_travel_m = outage_travel_m, .finish_travel_m = finish_travel_m,
        .handover_blackout_start_ms = outage_start, .handover_gate_off_delay_ms = handover_gate_off,
        .handover_resume_delay_ms = handover_resume,
        .mixed_windows = mixed_windows, .mixed_false_detections = mixed_false_detections,
            .shell_windows = shell_windows, .shell_no_detection = shell_no_detection,
            .shell_bad_bearing = shell_bad_bearing, .max_missed_frames = max_missed_frames,
        .target_distance_m = active < count ? hypot(ball.x - beacons[active].x, ball.y - beacons[active].y) : 0.0,
        .has_field_diagnostics = with_navigation && nav.odometry.status == ODOM_VALID,
        .x_min_reserve_m = with_navigation ? (double)pose->x_m - nav.odometry.x_error_m - required_clearance_m : 0.0,
        .x_max_reserve_m = with_navigation ? (double)field->width_m - pose->x_m - nav.odometry.x_error_m - required_clearance_m : 0.0,
        .y_min_reserve_m = with_navigation ? (double)pose->y_m - nav.odometry.y_error_m - required_clearance_m : 0.0,
        .y_max_reserve_m = with_navigation ? (double)field->length_m - pose->y_m - nav.odometry.y_error_m - required_clearance_m : 0.0,
        .final_x_m = ball.x, .final_y_m = ball.y,
        .estimated_x_m = with_navigation ? pose->x_m : 0.0, .estimated_y_m = with_navigation ? pose->y_m : 0.0,
        .x_error_m = with_navigation ? nav.odometry.x_error_m : 0.0,
        .y_error_m = with_navigation ? nav.odometry.y_error_m : 0.0,
        .closest_target_distance_m = closest_target_distance_m,
        .target_observations = target_observations, .target_unusable_observations = target_unusable_observations,
        .target_max_inside_ticks = target_max_inside_ticks, .target_required_inside_ticks = trigger_ticks,
        .last_head_fresh = mission->recent_frame, .last_head_detected = mission->received.detected,
        .last_head_quality = mission->received.quality, .last_head_lock_frames = mission->lock_frames,
        .last_head_reference_valid = with_navigation && nav.head_reference_valid};
}

static CourseResult run_virtual_course(const Point *beacons, size_t count, double heading, CourseModel model)
{
    return run_course_with_head_error(beacons, count, heading, model, 0.0, &nominal_course, &field_limit,
                                      BODY_UNRANGED_SPEED_MPS);
}

static bool parse_surveyed_course(const char *argument, FieldLimit *field, FieldPose *start, Point lamps[5])
{
    float values[18];
    for (unsigned i = 0; i < 18u; ++i) {
        char *end;
        const float value = strtof(argument, &end);
        if (end == argument || !isfinite(value) || *end != (i < 17u ? ',' : '\0')) {
            return false;
        }
        values[i] = value;
        if (i < 17u) argument = end + 1;
    }
    field->width_m = values[0];
    field->length_m = values[1];
    field->position_margin_m = RT1186_BENCH_POSITION_MARGIN_M + values[2];
    *start = (FieldPose){.x_m = values[3], .y_m = values[4], .heading_rad = values[5],
                        .position_error_m = values[6], .heading_error_rad = values[7]};
    for (unsigned i = 0; i < 5u; ++i) {
        lamps[i] = (Point){values[8u + 2u * i], values[9u + 2u * i]};
    }
    return field_speed_limit_with_error(field, start->x_m, start->y_m,
                                        start->position_error_m, start->position_error_m) > 0.0f;
}

static void sweep_orders(const Point *lamps, double heading, const char *layout,
                         CourseModel model, const CourseConditions *conditions, const FieldLimit *field,
                         float pursuit_mps, const char *selected, bool field_diagnostics,
                         unsigned used, unsigned *order, unsigned depth)
{
    if (depth == 5u) {
        if (selected != NULL) {
            char digits[6];
            for (unsigned i = 0; i < 5; ++i) digits[i] = (char)('1' + order[i]);
            digits[5] = '\0';
            if (strstr(selected, digits) == NULL) return;
        }
        Point course[5];
        for (unsigned i = 0; i < 5; ++i) course[i] = lamps[order[i]];
#ifdef TEST_FINISH_BATCH
        trace_layout = layout;
        trace_order = 0;
        for (unsigned i = 0; i < 5; ++i) trace_order = 10u*trace_order + order[i]+1u;
#endif
        noise_state = conditions->seed;
        const CourseResult result = run_course_with_head_error(course, 5u, heading, model, 0.0, conditions, field,
                                                               pursuit_mps);
        const char *outcomes[] = {"complete", "position_limit", "field_hold", "timeout", "clearance_breach",
                                  "wheel_fault"};
        printf("%s,%u%u%u%u%u,%s,%u,%zu,%d,%.4f,%.4f,%.4f,%.4f", layout,
               order[0] + 1u, order[1] + 1u, order[2] + 1u, order[3] + 1u, order[4] + 1u,
               outcomes[result.outcome], result.time_ms, result.triggers, (int)result.final_mode,
               (double)result.field_cap_mps, (double)result.position_error_m, (double)result.yaw_rate_rad_s,
               result.target_distance_m);
        if (conditions->wheel_coast_mps2 > 0.0) {
            printf(",%.4f,%.4f,%.4f,%u,%d", result.min_clearance_m, result.outage_travel_m,
                   result.finish_travel_m, result.finish_settle_ms, (int)result.wheel_fault);
        }
        if (field_diagnostics) {
            if (result.has_field_diagnostics) {
                printf(",%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,",
                       result.x_min_reserve_m, result.x_max_reserve_m, result.y_min_reserve_m, result.y_max_reserve_m,
                       result.final_x_m, result.final_y_m, result.estimated_x_m, result.estimated_y_m,
                       result.x_error_m, result.y_error_m);
                if (result.closest_target_distance_m < INFINITY) printf("%.5f", result.closest_target_distance_m);
                printf(",%u,%u,%u,%u,%u,%u,%u,%u,%u", result.target_observations, result.target_unusable_observations,
                       result.target_max_inside_ticks, result.target_required_inside_ticks,
                       (unsigned)result.last_head_fresh, (unsigned)result.last_head_detected, result.last_head_quality,
                       result.last_head_lock_frames, (unsigned)result.last_head_reference_valid);
            } else {
                for (unsigned i = 0; i < 20u; ++i) putchar(',');
            }
        }
        if (conditions->handover_switch) {
            const uint32_t times[] = {result.handover_blackout_start_ms, result.handover_gate_off_delay_ms,
                                      result.handover_resume_delay_ms};
            for (unsigned i = 0; i < sizeof times / sizeof times[0]; ++i) {
                putchar(',');
                if (result.handover_blackout_start_ms != UINT32_MAX && times[i] != UINT32_MAX) printf("%u", times[i]);
            }
        }
#ifdef TEST_SWEEP_SWITCH_SPLICE
        printf(",%u,%u", result.mixed_windows, result.mixed_false_detections);
#endif
#ifdef TEST_SWEEP_SHELL_RETENTION
        printf(",%u,%u,%u,%u", result.shell_windows, result.shell_no_detection, result.shell_bad_bearing,
               result.max_missed_frames);
#endif
#ifdef TEST_SWEEP_UART_PHASE
        const OpticalStats timing = result.optical;
        printf(",4,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u", (unsigned)TEST_SWEEP_UART_PHASE,
               (unsigned)TEST_SWEEP_UART_JITTER, timing.windows, timing.dropped, timing.delivered, timing.double_ticks,
               timing.max_gap, timing.max_age, timing.crossings, timing.stale_bearings, timing.first_drive_ms);
#ifdef TEST_MOUNT_DEG
        printf(",%u,%u,%u,%.6f,%.6f", timing.near_drive, timing.near_wrong, timing.near_reverse,
               timing.near_abs_deg, timing.near_peak_deg);
#endif
#endif
        putchar('\n');
        return;
    }
    for (unsigned i = 0; i < 5; ++i) {
        const unsigned bit = 1u << i;
        if (used & bit) continue;
        order[depth] = i;
        sweep_orders(lamps, heading, layout, model, conditions, field, pursuit_mps, selected, field_diagnostics,
                     used | bit, order, depth + 1u);
    }
}

static void check_course_sensitivity(const Point *lamps)
{
    const unsigned orders[][5] = {{1, 3, 4, 2, 5}, {1, 4, 3, 2, 5}, {2, 4, 3, 1, 5}, {3, 1, 4, 2, 5}};
    const CourseModel profiles[] = {COURSE_NAVIGATION, COURSE_GYRO_BOUNDS, COURSE_WHEEL_BOUNDS,
                                    COURSE_COMBINED_BOUNDS, COURSE_DIRECTIONAL_STOP, COURSE_LATERAL_ERROR};
    const char *names[] = {"baseline", "gyro", "wheels", "combined", "directional_stop", "lateral_error"};
    const char *outcomes[] = {"complete", "position_limit", "field_hold", "timeout"};
    puts("order,profile,outcome,time_ms,triggers,position_error_m,target_distance_m");
    for (size_t trial = 0; trial < sizeof orders / sizeof orders[0]; ++trial) {
        const unsigned *order = orders[trial];
        Point course[5];
        for (unsigned i = 0; i < 5; ++i) course[i] = lamps[order[i] - 1u];
        for (size_t p = 0; p < sizeof profiles / sizeof profiles[0]; ++p) {
            noise_state = 12345u;
            const CourseResult result = run_virtual_course(course, 5u, -1.5, profiles[p]);
            printf("%u%u%u%u%u,%s,%s,%u,%zu,%.4f,%.4f\n",
                   order[0], order[1], order[2], order[3], order[4], names[p],
                   outcomes[result.outcome], result.time_ms, result.triggers,
                   (double)result.position_error_m, result.target_distance_m);
        }
    }
}

static void check_head_yaw_sensitivity(const Point *lamps)
{
    const unsigned orders[][5] = {{1, 2, 3, 4, 5}, {1, 3, 4, 2, 5}, {1, 4, 3, 2, 5},
                                  {2, 4, 3, 1, 5}, {3, 1, 4, 2, 5}};
    const double peaks[] = {0, 3, 6, 10};
    const char *outcomes[] = {"complete", "position_limit", "field_hold", "timeout"};
    puts("order,peak_head_deg,outcome,time_ms,triggers,position_error_m,target_distance_m,additional_hold_ms");
    for (size_t trial = 0; trial < sizeof orders / sizeof orders[0]; ++trial) {
        const unsigned *order = orders[trial];
        Point course[5];
        for (unsigned i = 0; i < 5; ++i) course[i] = lamps[order[i] - 1u];
        for (size_t j = 0; j < sizeof peaks / sizeof peaks[0]; ++j) {
            noise_state = 12345u;
            const CourseResult result = run_course_with_head_error(course, 5u, -1.5, COURSE_COMBINED_BOUNDS,
                                                                   peaks[j], &nominal_course, &field_limit,
                                                                   BODY_UNRANGED_SPEED_MPS);
            printf("%u%u%u%u%u,%.0f,%s,%u,%zu,%.4f,%.4f,%u\n", order[0], order[1], order[2], order[3], order[4],
                   peaks[j], outcomes[result.outcome], result.time_ms, result.triggers,
                   (double)result.position_error_m, result.target_distance_m, result.additional_hold_ticks * 5u);
        }
    }
}

int main(int argc, char **argv)
{
    prepare_calibration();
#if defined(HEAD_BENCH_ALIAS_DIAGNOSTIC)
    if (argc == 2 && strcmp(argv[1], "--alias-diagnostic") == 0) {
        check_alias_diagnostic();
        return 0;
    }
#endif
    const Point course_a[] = {{1.1, 4.9}, {4.7, 5.2}, {3.1, 2.3}, {0.9, 1.1}, {4.7, 0.9}};
    const Point course_b[] = {{4.7, 5.4}, {4.0, 1.4}, {1.6, 1.7}, {1.4, 5.2}, {3.2, 4.0}};
    if (argc >= 2 && strcmp(argv[1], "--sweep-courses") == 0) {
#ifdef TEST_BENCH160_STEP_NS
        for (unsigned ch = 5; ch < 8; ++ch)
            calibration.channels[ch].azimuth_rad = (float)(2.0 * PI * ((double)ch-8.0) / 8.0);
        beacon_prepare_axes(&calibration);
#endif
#ifdef HEAD_BENCH_REJECT_10K
        calibration.check_carrier_phase = true;
#endif
#ifdef TEST_SWEEP_BEARING_CHECK
        calibration.check_bearing_consistency = true;
#endif
        CourseModel model = COURSE_NAVIGATION;
        if (argc >= 3) {
            const char *profile = argv[2];
            if (strcmp(profile, "gyro") == 0) {
                model = COURSE_GYRO_BOUNDS;
            } else if (strcmp(profile, "wheels") == 0) {
                model = COURSE_WHEEL_BOUNDS;
            } else if (strcmp(profile, "combined") == 0) {
                model = COURSE_COMBINED_BOUNDS;
            } else if (strcmp(profile, "edge_dynamics") == 0) {
                model = COURSE_EDGE_DYNAMICS;
            } else if (strcmp(profile, "constant_gyro_scale") == 0) {
                model = COURSE_CONSTANT_GYRO_SCALE;
            } else if (strcmp(profile, "constant_wheel_scale") == 0) {
                model = COURSE_CONSTANT_WHEEL_SCALE;
            } else if (strcmp(profile, "gyro_rate_integral") == 0) {
                model = COURSE_RATE_INTEGRAL;
            } else if (strcmp(profile, "baseline") != 0) {
                fputs("Unknown --sweep-courses profile\n", stderr);
                return 2;
            }
        }
        const CourseConditions *conditions = &nominal_course;
        CourseConditions late_narrow_conditions;
        if (argc >= 4) {
            if (strcmp(argv[3], "offset") == 0) {
                conditions = &offset_course;
            } else if (strcmp(argv[3], "delayed_outage") == 0) {
                conditions = &delayed_outage_course;
            } else if (strcmp(argv[3], "wheel_slip") == 0) {
                conditions = &wheel_slip_course;
            } else if (strcmp(argv[3], "narrow_trigger") == 0) {
                conditions = &narrow_trigger_course;
            } else if (strcmp(argv[3], "narrow_trigger_head") == 0) {
                conditions = &narrow_trigger_head_course;
            } else if (strcmp(argv[3], "narrow_trigger_head_late_outage") == 0) {
                late_narrow_conditions = narrow_trigger_head_course;
                late_narrow_conditions.outage_start_ms = delayed_outage_course.outage_start_ms;
                late_narrow_conditions.outage_end_ms = delayed_outage_course.outage_end_ms;
                conditions = &late_narrow_conditions;
            } else if (strcmp(argv[3], "nominal") != 0) {
                fputs("Unknown --sweep-courses scenario\n", stderr);
                return 2;
            }
        }
        const bool field_extremes = argc >= 5 && strcmp(argv[4], "edge") == 0;
        const bool rectangular = argc >= 5 && strcmp(argv[4], "rectangular") == 0;
        if (argc >= 5 && !field_extremes && !rectangular && strcmp(argv[4], "standard") != 0) {
            fputs("--sweep-courses accepts one layout set: standard, edge, rectangular\n", stderr);
            return 2;
        }
        float pursuit_mps = BODY_UNRANGED_SPEED_MPS;
        if (argc >= 6 && strcmp(argv[5], "default") != 0) {
            char *end;
            pursuit_mps = strtof(argv[5], &end);
            if (end == argv[5] || *end != '\0' || !isfinite(pursuit_mps) || pursuit_mps < 0.10f || pursuit_mps > 0.50f) {
                fputs("Pursuit speed must be within 0.10 to 0.50 m/s\n", stderr);
                return 2;
            }
        }
        FieldLimit sweep_field = field_limit;
        if (argc >= 7 && strcmp(argv[6], "default") != 0) {
            char *end;
            const float brake = strtof(argv[6], &end);
            if (end == argv[6] || *end != '\0' || !isfinite(brake) || brake < 0.05f || brake > 2.0f) {
                fputs("Planner deceleration must be within 0.05 to 2.00 m/s^2\n", stderr);
                return 2;
            }
            sweep_field.brake_mps2 = brake;
        }
        CourseConditions coast_conditions;
        if (argc >= 8 && strcmp(argv[7], "default") != 0) {
            char *end;
            const float coast = strtof(argv[7], &end);
            if (end == argv[7] || *end != '\0' || !isfinite(coast) || coast < 0.05f || coast > 2.0f) {
                fputs("Wheel coast deceleration must be within 0.05 to 2.00 m/s^2\n", stderr);
                return 2;
            }
            coast_conditions = *conditions;
            coast_conditions.wheel_coast_mps2 = coast;
            conditions = &coast_conditions;
        }
        if (argc >= 9 && strcmp(argv[8], "default") != 0) {
            char *end;
            const unsigned long timeout = strtoul(argv[8], &end, 10);
            if (conditions->wheel_coast_mps2 <= 0.0 || end == argv[8] || *end != '\0' || timeout < WHEEL_REVERSE_TIMEOUT_MS ||
                timeout > WHEEL_MAX_REVERSE_TIMEOUT_MS) {
                fputs("Reverse timeout must be within 600 to 5000 ms\n", stderr);
                return 2;
            }
            coast_conditions.reverse_timeout_ms = (uint32_t)timeout;
        }
        const char *selected = argc >= 10 && strcmp(argv[9], "default") != 0 ? argv[9] : NULL;
        if (argc > 16 || (argc >= 11 && strcmp(argv[10], "bench_clearance") != 0 && strcmp(argv[10], "default") != 0)) {
            fputs("Unknown --sweep-courses clearance mode\n", stderr);
            return 2;
        }
        if (argc >= 11 && strcmp(argv[10], "bench_clearance") == 0) {
            sweep_field.footprint_m = RT1186_BENCH_FOOTPRINT_M;
            sweep_field.position_margin_m = RT1186_BENCH_POSITION_MARGIN_M + RT1186_BENCH_BOUNDARY_MARGIN_M;
        }
        CourseConditions trial_conditions;
        if (argc >= 12 && strcmp(argv[11], "default") != 0) {
            if (strcmp(argv[11], "interior_arc") != 0 || conditions->wheel_coast_mps2 <= 0.0 ||
                strcmp(argv[10], "bench_clearance") != 0) {
                fputs("Interior arc trial requires bench clearance and simulated coasting\n", stderr);
                return 2;
            }
            trial_conditions = *conditions;
            trial_conditions.interior_arc = true;
            conditions = &trial_conditions;
        }
        const bool field_diagnostics = argc >= 13 && strcmp(argv[12], "field_diagnostics") == 0;
        if (argc >= 13 && !field_diagnostics && strcmp(argv[12], "default") != 0) {
            fputs("Unknown --sweep-courses diagnostic mode\n", stderr);
            return 2;
        }
        CourseConditions handover_conditions;
        if (argc >= 14 && strcmp(argv[13], "default") != 0) {
            char *end;
            const char *token = argv[13];
            const bool individual_gaps = strchr(token, ',') != NULL;
            handover_conditions = *conditions;
            for (unsigned i = 0; i < 4u; ++i) {
                const unsigned long gap = strtoul(token, &end, 10);
                const bool more = individual_gaps && i < 3u;
                if (end == token || *end != (more ? ',' : '\0') || gap > 1000u) {
                    fputs("Use one lamp gap or four comma-separated gaps within 0 to 1000 ms\n", stderr);
                    return 2;
                }
                handover_conditions.lamp_gap_ms[i] = (uint32_t)gap;
                if (more) token = end + 1;
            }
            conditions = &handover_conditions;
        }
        CourseConditions surveyed_conditions;
        Point surveyed_lamps[5];
        FieldPose surveyed_start;
        const bool use_survey = argc >= 15 && strcmp(argv[14], "default") != 0;
        if (use_survey) {
            if (field_extremes || rectangular || !parse_surveyed_course(argv[14], &sweep_field, &surveyed_start, surveyed_lamps)) {
                fputs("Invalid surveyed course geometry\n", stderr);
                return 2;
            }
            surveyed_conditions = *conditions;
            surveyed_conditions.surveyed_start = &surveyed_start;
            /* Survey errors bound the anchor. Do not inject a second, unrelated preset start offset. */
            surveyed_conditions.start_dx_m = 0.0;
            surveyed_conditions.start_dy_m = 0.0;
            surveyed_conditions.start_yaw_error_rad = 0.0;
            conditions = &surveyed_conditions;
        }
        CourseConditions blackout_conditions;
        if (argc == 16) {
            const char *spec = argv[15];
            char *end;
            if (*spec < '1' || *spec > '4' || spec[1] != ',') {
                fputs("Expected a handover switch from 1 to 4\n", stderr);
                return 2;
            }
            const unsigned long duration = strtoul(spec + 2, &end, 10);
            if (end == spec + 2 || *end != '\0' || duration < 200u || duration > 1000u || duration % 5u != 0u) {
                fputs("Handover outage must be 200 to 1000 ms in 5 ms steps\n", stderr);
                return 2;
            }
            blackout_conditions = *conditions;
            blackout_conditions.handover_switch = (uint32_t)(*spec - '0');
            blackout_conditions.handover_outage_ms = (uint32_t)duration;
            conditions = &blackout_conditions;
        }
        unsigned order[5];
#ifdef TEST_SWEEP_HEAD_MIN_AMPLITUDE
        calibration.min_amplitude_counts = TEST_SWEEP_HEAD_MIN_AMPLITUDE;
#endif
#ifdef TEST_SWEEP_HEAD_BACKGROUND
        course_background = TEST_SWEEP_HEAD_BACKGROUND;
#endif
#ifdef TEST_FINISH_BATCH
        fputs("layout,order,completion_ms,after_ms,end_ms,rx_ms,transition,detected,quality,lock,drive,gate,travel_m\n", stderr);
#endif
#ifdef TEST_FINISH_TRACE
        fputs("width_m,length_m,completion_ms,after_ms,stale_windows,sequence,received_ms,detected,"
              "lock,drive,gate,body_mode,travel_m\n", stderr);
#endif
#ifdef TEST_BEARING_ERRORS
        fputs("event,width_m,length_m,ms,active_index,lit,transition,previous_drive_enabled,distance_m,"
              "true_deg,observed_deg,peak_counts,directionality,speed_mps\n", stderr);
#endif
#ifdef TEST_STREAM_REASONS
        fputs("width_m,length_m,ms,active_index,distance_mm,bearing_deg,pitch_deg,last_peak,last_neighbor,"
              "reason,wrong,transition,previous_drive\n", stderr);
#endif
#ifdef TEST_APPROACH_TRACE
        fputs("width_m,length_m,active_index,ms,distance_m,speed_mps,yaw_rad_s,true_deg,received_deg,bias_deg,"
              "detected,lock,reference,overspeed,mode,drive,field_cap_mps,request_mps,request_yaw_rad_s\n", stderr);
#endif
#ifdef TEST_SWEEP_HEAD_MIN_TONE_FRACTION
        calibration.min_tone_fraction = TEST_SWEEP_HEAD_MIN_TONE_FRACTION;
        calibration.check_carrier_phase = true;
#endif
#ifdef TEST_FIXED_POSES
        fixed_pose_grid();
        return 0;
#endif
        fputs("layout,order,outcome,time_ms,triggers,final_mode,field_cap_mps,position_error_m,yaw_rate_rad_s,target_distance_m", stdout);
        if (conditions->wheel_coast_mps2 > 0.0) {
            fputs(",min_clearance_m,outage_travel_m,finish_travel_m,finish_settle_ms,wheel_fault", stdout);
        }
        if (field_diagnostics) {
            fputs(",x_min_reserve_m,x_max_reserve_m,y_min_reserve_m,y_max_reserve_m"
                  ",sim_x_m,sim_y_m,estimated_x_m,estimated_y_m,x_error_m,y_error_m,closest_target_distance_m"
                  ",target_observations,target_unusable_observations,target_max_inside_ticks,target_required_inside_ticks"
                  ",last_head_fresh,last_head_detected,last_head_quality,last_head_lock_frames,last_head_reference_valid", stdout);
        }
        if (conditions->handover_switch) {
            fputs(",handover_blackout_start_ms,handover_gate_off_delay_ms,handover_resume_delay_ms", stdout);
        }
#ifdef TEST_SWEEP_SWITCH_SPLICE
        fputs(",mixed_windows,mixed_false_detections", stdout);
#endif
#ifdef TEST_SWEEP_SHELL_RETENTION
        fputs(",shell_windows,shell_no_detection,shell_bad_bearing,max_missed_frames", stdout);
#endif
#ifdef TEST_SWEEP_UART_PHASE
        fputs(",frame_ms,capture_phase_ms,jitter_ms,windows,dropped,delivered,two_rx_ticks,max_rx_gap_ms,"
              "drive_max_age_bound_ms,transition_windows,transition_bad_bearings,first_drive_ms", stdout);
#ifdef TEST_MOUNT_DEG
        fputs(",near_drive_ticks,near_wrong_ticks,near_reverse_ticks,near_abs_deg_sum,near_peak_deg", stdout);
#endif
#endif
        putchar('\n');
        if (use_survey) {
            sweep_orders(surveyed_lamps, surveyed_start.heading_rad, "survey", model, conditions, &sweep_field,
                         pursuit_mps, selected, field_diagnostics, 0u, order, 0u);
        } else if (field_extremes) {
            const Point course_c[] = {{0.65, 4.35}, {4.35, 4.35}, {2.50, 2.65}, {0.65, 1.30}, {4.35, 0.65}};
            const Point course_d[] = {{0.65, 6.35}, {6.35, 6.35}, {3.45, 3.65}, {0.65, 1.30}, {6.35, 0.65}};
            FieldLimit square = sweep_field;
            square.width_m = square.length_m = 5.0f;
            sweep_orders(course_c, -1.5, "C", model, conditions, &square, pursuit_mps, selected, field_diagnostics, 0u, order, 0u);
            square.width_m = square.length_m = 7.0f;
            sweep_orders(course_d, -1.5, "D", model, conditions, &square, pursuit_mps, selected, field_diagnostics, 0u, order, 0u);
        } else if (rectangular) {
            const Point course_e[] = {{0.65, 6.35}, {4.35, 6.15}, {2.30, 4.15}, {0.85, 1.60}, {4.25, 0.65}};
            const Point course_f[] = {{6.20, 0.65}, {6.35, 4.25}, {3.10, 2.65}, {0.65, 4.35}, {2.15, 0.80}};
            FieldLimit rectangle = sweep_field;
            rectangle.width_m = 5.0f;
            rectangle.length_m = 7.0f;
            sweep_orders(course_e, -0.7, "E", model, conditions, &rectangle, pursuit_mps, selected, field_diagnostics, 0u, order, 0u);
            rectangle.width_m = 7.0f;
            rectangle.length_m = 5.0f;
            sweep_orders(course_f, 2.55, "F", model, conditions, &rectangle, pursuit_mps, selected, field_diagnostics, 0u, order, 0u);
        } else {
            sweep_orders(course_a, -1.5, "A", model, conditions, &sweep_field, pursuit_mps, selected, field_diagnostics, 0u, order, 0u);
            sweep_orders(course_b, 2.8, "B", model, conditions, &sweep_field, pursuit_mps, selected, field_diagnostics, 0u, order, 0u);
        }
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--course-sensitivity") == 0) {
        check_course_sensitivity(course_a);
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--head-yaw-sensitivity") == 0) {
        check_head_yaw_sensitivity(course_a);
        return 0;
    }
    check_optical_detection();
#ifdef HEAD_BENCH_REJECT_10K
    check_trigger_rejection();
#endif
#ifdef TEST_WEAK_CARRIER
    check_weak_carrier();
#endif
    check_optical_aliases();
    check_carrier_phase();
    check_bearing_consistency();
    check_packets();
    check_stream_recovery();
    check_si24_link();
    check_imu();
    check_mission_failures();
    check_capture_recovery();
    check_head_reboot_quiet();
    check_alignment_after_optical_loss();
    check_approach_limits();
    check_validated_crossing_cap();
    check_approach_accel_calibration();
    check_bearing_range();
    check_drive_control();
    check_wheel_loop();
    check_wheel_lower_cap();
    check_wheel_paired_coast();
    check_wheel_differential_launch();
    check_fixture_wheel_loop();
    check_low_speed_encoder_progress();
    check_wheel_wrong_direction();
    check_wheel_reverse_rebound();
    check_field_limit();
    check_navigation_overspeed();
    check_navigation_range_after_relock();
    check_odometry();
    check_constant_gyro_scale();
    check_constant_wheel_scale();
    check_rate_integral();
    check_odometry_axis_error();
    check_timed_head_heading();
    check_bearing_age_without_history();
    check_navigation_trace();
    unsigned trigger_ticks = 0;
    assert(!beacon_crossed(0.05, 0.05, 3u, &trigger_ticks));
    assert(!beacon_crossed(0.051, 0.05, 3u, &trigger_ticks) && trigger_ticks == 0u);
    assert(!beacon_crossed(0.04, 0.05, 3u, &trigger_ticks));
    assert(!beacon_crossed(0.04, 0.05, 3u, &trigger_ticks));
    assert(beacon_crossed(0.05, 0.05, 3u, &trigger_ticks) && trigger_ticks == 0u);
    CourseResult a = run_virtual_course(course_a, sizeof course_a / sizeof course_a[0], -1.5, COURSE_IDEAL);
    CourseResult b = run_virtual_course(course_b, sizeof course_b / sizeof course_b[0], 2.8, COURSE_IDEAL);
    assert(a.outcome == COURSE_FINISHED && b.outcome == COURSE_FINISHED);
    printf("Virtual courses: 10/10 modeled triggers, %.2f and %.2f s with 250 ms packet loss each\n",
           a.time_ms * 0.001, b.time_ms * 0.001);
    a = run_virtual_course(course_a, sizeof course_a / sizeof course_a[0], -1.5, COURSE_WHEELS);
    b = run_virtual_course(course_b, sizeof course_b / sizeof course_b[0], 2.8, COURSE_WHEELS);
    assert(a.outcome == COURSE_FINISHED && b.outcome == COURSE_FINISHED);
    printf("Virtual courses with wheel feedback: 10/10 modeled triggers, %.2f and %.2f s "
           "with packet loss, quantized encoders and reduced effort gain\n", a.time_ms * 0.001, b.time_ms * 0.001);
    a = run_virtual_course(course_a, sizeof course_a / sizeof course_a[0], -1.5, COURSE_NAVIGATION);
    b = run_virtual_course(course_b, sizeof course_b / sizeof course_b[0], 2.8, COURSE_NAVIGATION);
    assert(a.outcome == COURSE_FINISHED && b.outcome == COURSE_FINISHED);
    printf("Virtual courses with on-board odometry: 10/10 modeled triggers, %.2f and %.2f s "
           "with delayed optical packets, jitter and outage\n", a.time_ms * 0.001, b.time_ms * 0.001);
    const CourseResult limited = run_virtual_course(course_a, sizeof course_a / sizeof course_a[0],
                                                    -1.5, COURSE_ODOMETRY_LIMIT);
    assert(limited.outcome == COURSE_POSITION_LIMIT);
    printf("Virtual course with wider odometry bounds: drive cut at %.3f s after %zu/5 modeled triggers\n",
           limited.time_ms * 0.001, limited.triggers);
    return 0;
}
