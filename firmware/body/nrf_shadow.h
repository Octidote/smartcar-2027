#ifndef SILICON_NRF_SHADOW_H
#define SILICON_NRF_SHADOW_H

#include "navigation.h"
#include "si24_bench_bus.h"

#if !defined(RADIO_NRF24L01) || SI24_BENCH_CHANNEL != 42
#error "The receive-only shadow fixture requires the NRF1 channel 42 pair"
#endif
#if defined(RT1186_POWERED_NAVIGATION) || defined(RT1186_POWERED_WHEEL_BENCH) || defined(RT1186_WHEEL_LOOP_BENCH)
#error "No motor builds are permitted in the NRF1 shadow fixture"
#endif
#if !defined(NRF_SHADOW_SENSORS) || (NRF_SHADOW_SENSORS != 0 && NRF_SHADOW_SENSORS != 1)
#error "Explicitly select stationary reference (0) or physical IMU and encoder inputs (1)"
#endif

#ifdef SWEEP_RADIO_FIXTURE
#include "../common/sweep_session.h"
#define SHADOW_SESSION SWEEP_SESSION
#define SHADOW_BURST SWEEP_BURST
#define SHADOW_MAGIC UINT32_C(0x31525353)
#else
#define SHADOW_SESSION RADIO_BENCH_SESSION
#define SHADOW_BURST NRF_WINDOWS
#define SHADOW_MAGIC UINT32_C(0x3148534e)
#endif

enum {
    SHADOW_PERIOD = CTRL_TASK_US / 1000, SHADOW_SETTLE = 30, SHADOW_WINDOW = 180,
    SHADOW_LIMIT = SHADOW_SETTLE + SHADOW_WINDOW, SHADOW_SLOTS = 48,
    SHADOW_AGE_BUDGET = 6, SHADOW_TAIL = 120, SHADOW_IDLE_TIMEOUT = 60000,
    SHADOW_RUNNING = 0, SHADOW_FINISHED = 1, SHADOW_RADIO = 2, SHADOW_SENSOR = 3,
    SHADOW_TIMING = 4, SHADOW_EMPTY = 5, SHADOW_INTERNAL = 6, SHADOW_MANUAL = 7,
    SHADOW_PERMIT = 1u, SHADOW_STOP = 2u, SHADOW_FRESH = 4u, SHADOW_REFERENCE = 8u,
    SHADOW_DETECTED = 16u, SHADOW_GATE_RAM = 32u, SHADOW_LINK_GAP = 64u
};

typedef struct {
    uint32_t time_ms;
    uint16_t sequence, age;
    int16_t bearing;
    uint8_t quality, lock;
    uint16_t range_mm;
    uint8_t detected, reserved;
} ShadowFrame;

typedef struct {
    uint32_t time_ms, left, right;
    float speed, yaw, effort_left, effort_right;
    uint16_t sequence, rx_age;
    uint8_t mode, flags, lock, fault;
    uint16_t imu_age, missed;
    float heading_rad, field_cap;
    uint32_t gaps;
} ShadowTick;

typedef struct {
    uint32_t magic, version, physical_inputs, reason;
    uint32_t start_ms, first_ms, latest_ms, end_ms;
    uint32_t polls, gaps, rejected, missed;
    uint32_t ticks, nav_done, peak_poll_ms, imu_samples;
    uint32_t phase_errors, bus_errors, tick_late, ready;
    ShadowTick tick[SHADOW_SLOTS];
} ShadowReport;

typedef struct {
    uint32_t session, channel, count, overflow;
    ShadowFrame frames[SHADOW_BURST];
} ShadowFrames;

extern volatile ShadowReport shadow_report;
extern volatile ShadowFrames shadow_frames;
extern volatile uint32_t shadow_stop;
void shadow_begin(uint32_t now);
void shadow_abort(uint32_t reason, uint32_t now);
void shadow_input(const TimedImu *imu);
void shadow_poll(Si24Link *link, uint32_t now);
void shadow_clock(uint32_t now, const WheelEncoders *encoders);
void shadow_receive(Si24Result result, const uint8_t *bytes, uint32_t arrival);
#endif
