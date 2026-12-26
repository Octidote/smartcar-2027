#ifndef SMARTCAR_BEACON_H
#define SMARTCAR_BEACON_H

#include <stdbool.h>
#include <stdint.h>

#if defined(HEAD_BENCH_ALIAS_DIAGNOSTIC)
/* 40 kHz is exactly two carrier cycles per five samples at this bench rate. */
enum { BEACON_SAMPLE_HZ = 100000, BEACON_BLOCK_SAMPLES = 160 };
#elif defined(HEAD_BENCH_150K)
enum { BEACON_SAMPLE_HZ = 150000, BEACON_BLOCK_SAMPLES = 150 };
#else
enum { BEACON_SAMPLE_HZ = 160000, BEACON_BLOCK_SAMPLES = 160 };
#endif

enum {
    BEACON_CHANNELS = 8,
    BEACON_BLOCKS = 4,
    BEACON_SAMPLES = BEACON_BLOCK_SAMPLES * BEACON_BLOCKS,
    BEACON_ADC_MAX = 4095
};

typedef struct {
    float azimuth_rad;
    float gain_correction;
} BeaconChannel;

typedef struct {
    BeaconChannel channels[BEACON_CHANNELS];
    float min_amplitude_counts;
    float min_tone_fraction;
    float min_directionality;
    /* Bench experiment: reject carriers drifting too far from 40 kHz. */
    bool check_carrier_phase;
    /* Require a quorum of block directions consistent with the window. */
    bool check_bearing_consistency;
} BeaconCalibration;

#ifdef HEAD_BENCH_QUEUED
/* Call once before starting the isolated UART bench. Axes remain immutable. */
void beacon_prepare_axes(const BeaconCalibration *settings);
#endif

typedef struct {
    float bearing_rad;
    float peak_counts;
    float directionality;
    bool detected;
} BeaconObservation;

typedef struct {
    uint16_t mean_counts;
    uint16_t carrier_peak_counts;
    uint16_t tone_permille;
    uint16_t rail_samples;
} BeaconChannelReading;

typedef struct {
    BeaconChannelReading channels[BEACON_CHANNELS];
} BeaconDiagnostics;

/* MCXA153 command 1 sweeps ADC0_A0..A6. Command 2 adds ADC0_A9. */
enum {
    BEACON_ADC_FIRST_COMMAND = 1,
    BEACON_ADC_LAST_COMMAND = 2,
    BEACON_ADC_LAST_CHANNEL = 9,
#ifdef HEAD_BENCH_150K
    BEACON_DMA_SCANS = 30,
#else
    BEACON_DMA_SCANS = 32,
#endif
    BEACON_DMA_WORDS = BEACON_DMA_SCANS * BEACON_CHANNELS,
};

typedef struct {
    int32_t i_sum;
    int32_t q_sum;
    uint32_t sample_sum;
    uint32_t rail_hits;
    uint64_t squared_sum;
    uint32_t window_sum;
    float carrier_energy;
    float signal_energy;
    float block_tones[BEACON_BLOCKS];
    float block_i[BEACON_BLOCKS];
    float block_q[BEACON_BLOCKS];
#if defined(HEAD_BENCH_REJECT_10K)
    int32_t trigger_phase[16];
    unsigned trigger_index;
#endif
#if defined(HEAD_BENCH_ALIAS_DIAGNOSTIC)
    uint16_t partial_cycle[4];
#endif
} BeaconChannelAccumulator;

/* Zero-initialize before the first DMA chunk or after restarting the ADC. */
typedef struct {
#ifdef HEAD_BENCH_150K
    int32_t bins[BEACON_CHANNELS][15];
    int32_t iq[BEACON_CHANNELS][BEACON_BLOCKS][2];
#ifdef TEST_STREAM_COHERENT
    int32_t harmonics[BEACON_CHANNELS][6];
#endif
    bool clipped;
    bool trigger;
#else
    BeaconChannelAccumulator channels[BEACON_CHANNELS];
#endif
    uint32_t next_chunk;
    unsigned scans;
    bool have_chunk;
} BeaconAcquisition;

typedef enum {
    BEACON_ACQUIRING,
    BEACON_WINDOW_READY,
    BEACON_WINDOW_DISCARDED,
} BeaconCaptureStatus;

/* Supply consecutive completed DMA chunks from trigger 0 in interrupt order.
 * hardware_loss covers trigger exceptions, FIFO overflow and DMA overrun.
 * The observation is cleared unless there is a fresh, complete window.
 * Optional diagnostics are written only when the result is BEACON_WINDOW_READY. */
BeaconCaptureStatus beacon_acquire(BeaconAcquisition *acquisition,
                                  const uint32_t words[BEACON_DMA_WORDS], uint32_t chunk,
                                  bool hardware_loss, const BeaconCalibration *calibration,
                                  BeaconObservation *observation, BeaconDiagnostics *diagnostics);

/* One complete acquisition window. Each channel has uniformly spaced samples. */
BeaconObservation beacon_observe(
    const uint16_t samples[BEACON_CHANNELS][BEACON_SAMPLES],
    const BeaconCalibration *calibration);

#endif
