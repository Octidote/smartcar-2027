/* NRF1 or SRF1 observation only. All three navigation callbacks below are RAM-only. */
#include "nrf_shadow.h"
#include "nrf_shadow_watch.h"

#include <math.h>
#include <stddef.h>
#include <stdatomic.h>

_Static_assert(SHADOW_PERIOD == 5 && SHADOW_WINDOW < (int)WHEEL_STALL_TIMEOUT_MS,
               "The short fixed fixture must stop before any normal stall trip");
_Static_assert(SHADOW_LIMIT / SHADOW_PERIOD < SHADOW_SLOTS, "No trace wrap");
_Static_assert(sizeof(ShadowFrame) == 16 && sizeof(ShadowFrames) == 16+16*SHADOW_BURST,
               "Shadow SWD format");
_Static_assert(sizeof(ShadowTick) == 52 && offsetof(ShadowReport, tick) == 80, "NSH1 SWD format");
_Static_assert(SHADOW_AGE_BUDGET >= (int)SI24_MIN_BENCH_BOUND_MS, "Timing envelope");
_Static_assert(HEAD_LOCK_FRAMES == 3 && START_STABLE_MS == 20, "Review permission timing if changed");

volatile ShadowReport shadow_report;
volatile ShadowFrames shadow_frames;
volatile uint32_t shadow_stop;

static BodyNavigation nav;
static BodyMission monitor;
static bool nav_active, start_pending, gap_pending, request, heartbeat;
static uint32_t next_tick, start_nav;
static TimedImu latest;
static float left, right;

static void record_gate(void *context, bool on) { (void)context; request = on; }
static void record_pulse(void *context, bool on) { (void)context; heartbeat = on; }
static bool record_effort(void *context, float l, float r)
{
    (void)context;
    if (!isfinite(l) || !isfinite(r) || fabsf(l) > 0.5f || fabsf(r) > 0.5f) return false;
    left = l;
    right = r;
    return true;
}

/* Same fixed, surveyed-in-software anchor and uncalibrated limits as the original
 * body bench. The radio estimate of 3 +/- 3 ms is a hypothesis, not a measurement. */
static const NavigationConfig config = {
    .field = {.width_m = RT1186_BENCH_FIELD_WIDTH_M, .length_m = RT1186_BENCH_FIELD_LENGTH_M,
              .footprint_m = RT1186_BENCH_FOOTPRINT_M, .position_margin_m = RT1186_BENCH_POSITION_MARGIN_M,
              .stop_latency_s = RT1186_BENCH_STOP_LATENCY_S, .brake_mps2 = RT1186_BENCH_BRAKE_MPS2,
              .max_speed_mps = RT1186_BENCH_MAX_SPEED_MPS},
    .odometry = {.gyro_rate_error_rad_s = 0.004f, .gyro_scale_error = 0.02f,
                 .distance_error_per_m = 0.04f, .residual_drift_mps = 0.002f,
                 .slip_disagreement_rad_s = 0.4f, .slip_drift_mps = 0.03f,
                 .max_position_error_m = 0.35f, .max_heading_error_rad = 0.25f},
    .speed_error_mps = 0.02f,
    .head_timing = {.use_history = true, .transport_ms = SHADOW_AGE_BUDGET/2,
                    .transport_uncertainty_ms = SHADOW_AGE_BUDGET/2},
};
static const WheelDriveConfig wheels = {
    .calibration = {{0.0003927f, 1, 0.12f, 0.8f, 0.7f, 1.2f},
                    {0.0003927f, 1, 0.12f, 0.8f, 0.7f, 1.2f}},
    .forward_scale = 0.935f, .yaw_arm_m = 0.036f, .max_wheel_mps = 0.35f,
    .max_feedback_mps = 1.0f, .max_effort = 0.5f, .wheel_accel_mps2 = 0.8f,
};

static void neutral(void)
{
    heartbeat = false;
    request = false;
    left = right = 0.0f;
}

void shadow_abort(uint32_t reason, uint32_t now)
{
    if (shadow_report.reason != SHADOW_RUNNING) return;
    neutral();
    nav_active = start_pending = false;
    body_mission_head_link_error(&monitor);
    if (!reason) reason = SHADOW_INTERNAL;
    if (reason == SHADOW_FINISHED && !watch_stopped()) reason = SHADOW_TIMING;
    watch_close(reason, now);
    shadow_report.end_ms = now;
    shadow_report.ready = 0u;
    atomic_thread_fence(memory_order_release);
    shadow_report.reason = reason;
}

void shadow_begin(uint32_t now)
{
    neutral();
    shadow_stop = 0u;
    watch_begin(now);
    nav_active = start_pending = gap_pending = false;
    latest = (TimedImu){0};
    /* Initializing a volatile aggregate by value may push all 2576 bytes. */
    volatile uint8_t *storage = (volatile uint8_t *)&shadow_report;
    for (size_t i = 0; i < sizeof shadow_report; ++i) storage[i] = 0u;
    shadow_report.magic = SHADOW_MAGIC;
    shadow_report.version = 1u;
    shadow_report.physical_inputs = NRF_SHADOW_SENSORS;
    shadow_report.start_ms = now;
    shadow_frames.session = SHADOW_SESSION;
    shadow_frames.channel = SI24_BENCH_CHANNEL;
    shadow_frames.count = shadow_frames.overflow = 0u;
    body_mission_init(&monitor, SHADOW_SESSION, now);
    if (!body_mission_set_head_transport(&monitor, SHADOW_AGE_BUDGET)) {
        shadow_abort(SHADOW_INTERNAL, now);
        return;
    }
    shadow_report.ready = 1u;
}

void shadow_input(const TimedImu *imu)
{
    if (!shadow_report.ready || !imu || !NRF_SHADOW_SENSORS) return;
    latest = *imu;
    ++shadow_report.imu_samples;
    if (imu->imu.saturated) shadow_abort(SHADOW_SENSOR, imu->time_ms);
}

static void lose_lock(void)
{
    ++shadow_report.gaps;
    watch_gap();
    body_mission_head_link_error(&monitor);
    if (nav_active) {
        body_mission_head_link_error(&nav.wheels.drive.mission);
        gap_pending = true;
        neutral();
    }
}

void shadow_receive(Si24Result result, const uint8_t *bytes, uint32_t arrival)
{
    if (!shadow_report.ready || result == SI24_IDLE) return;
    if (result != SI24_FRAME) {
        lose_lock();
        if (result != SI24_GAP) shadow_abort(SHADOW_RADIO, arrival);
        return;
    }
    HeadFrame f;
    const uint32_t n = shadow_frames.count;
    if (n >= SHADOW_BURST) {
        ++shadow_frames.overflow;
        shadow_abort(SHADOW_RADIO, arrival);
        return;
    }
    /* Each session is a single burst numbered from 1. An old or restarted head
     * cannot silently rejoin a burst. Generic range/UART frames are invalid. */
    const uint16_t previous = (uint16_t)(monitor.has_sequence ? monitor.received.sequence : 0u);
    if (!bytes || !head_frame_decode(bytes, HEAD_FRAME_SIZE, &f) || f.session != SHADOW_SESSION ||
        f.range_mm != 0u || f.sequence <= previous || f.sequence > SHADOW_BURST ||
#ifdef SWEEP_RADIO_FIXTURE
        f.sample_age_ms != SWEEP_AGE ||
#else
        f.sample_age_ms < 2u || f.sample_age_ms > 4u ||
#endif
        arrival - shadow_report.start_ms >= UINT32_C(0x80000000) ||
        !body_mission_receive(&monitor, bytes, HEAD_FRAME_SIZE, arrival)) {
        ++shadow_report.rejected;
        lose_lock();
        return;
    }
    if (!watch_packet(bytes, arrival)) {
        shadow_abort(SHADOW_INTERNAL, arrival);
        return;
    }
    if (n == 0u) {
        shadow_report.first_ms = arrival;
        start_pending = true;
    }
    shadow_report.missed += (uint32_t)f.sequence - previous - 1u;
    shadow_report.latest_ms = arrival;
    if (nav_active && !body_mission_receive(&nav.wheels.drive.mission, bytes, HEAD_FRAME_SIZE, arrival)) {
        shadow_abort(SHADOW_INTERNAL, arrival);
        return;
    }
    shadow_frames.frames[n] = (ShadowFrame){arrival, f.sequence, f.sample_age_ms, f.bearing_cdeg, f.quality,
                                          monitor.lock_frames, f.range_mm, (uint8_t)f.detected, 0u};
    atomic_thread_fence(memory_order_release);
    shadow_frames.count = n + 1u;
}

void shadow_poll(Si24Link *link, uint32_t now)
{
    if (!shadow_report.ready) return;
    if (!link || !link->ready || link->role != SI24_BODY) {
        shadow_abort(SHADOW_RADIO, now);
        return;
    }
    if (shadow_stop) {
        shadow_abort(SHADOW_MANUAL, now);
        return;
    }
    const uint32_t gap = now - link->last_poll_ms;
    if (gap == 0u) return;
    if (gap > shadow_report.peak_poll_ms) shadow_report.peak_poll_ms = gap;
    ++shadow_report.polls;
    uint8_t bytes[HEAD_FRAME_SIZE];
    uint32_t arrival = now;
    const Si24Result result = si24_poll(link, bytes, &arrival);
    shadow_receive(result, bytes, arrival);
}

static bool activate(uint32_t now, const WheelEncoders *sample)
{
    const WheelBoard board = {.set_gate_request = record_gate, .set_effort = record_effort,
                              .set_heartbeat = record_pulse};
    const FieldPose anchor = {.x_m = 0.65f, .y_m = 0.65f, .position_error_m = 0.01f,
                              .heading_error_rad = 0.01f};
    if (!navigation_init(&nav, &config, &anchor, &wheels, &board, sample, &latest, SHADOW_SESSION, now))
        return false;
    if (!watch_start(now)) return false;
    start_pending = false;
    nav_active = true;
    start_nav = now;
    next_tick = now + SHADOW_PERIOD;
    return true;
}

static void control(uint32_t now, const WheelEncoders *sample)
{
    const uint32_t elapsed = now - start_nav;
    const uint32_t index = shadow_report.ticks;
    const bool done = elapsed >= SHADOW_LIMIT;
    const BodyInputs input = {.start_permitted = !done && elapsed >= SHADOW_SETTLE, .stop_requested = done,
                              .drivetrain_healthy = true, .reference_valid = true,
                              .speed_ceiling_mps = RT1186_BENCH_MAX_SPEED_MPS};
    const BodyCommand cmd = navigation_tick(&nav, &input, sample, &latest, now);
    const BodyMission *m = &nav.wheels.drive.mission;
    const bool fresh = body_mission_head_current(m, now);
    const uint8_t flags = (uint8_t)((input.start_permitted ? SHADOW_PERMIT : 0) | (done ? SHADOW_STOP : 0) |
       (fresh ? SHADOW_FRESH : 0) | (nav.head_reference_valid ? SHADOW_REFERENCE : 0) |
       (m->received.detected ? SHADOW_DETECTED : 0) | (request ? SHADOW_GATE_RAM : 0) |
       (gap_pending ? SHADOW_LINK_GAP : 0));
    if (index >= SHADOW_SLOTS || request != cmd.drive_enabled ||
        (request && (!fresh || !nav.head_reference_valid || m->lock_frames < HEAD_LOCK_FRAMES ||
                     !m->received.detected || !input.start_permitted || heartbeat != nav.wheels.drive.heartbeat_level)) ||
        (!request && (left != 0.0f || right != 0.0f))) {
        shadow_abort(SHADOW_INTERNAL, now);
        return;
    }
    shadow_report.tick[index] = (ShadowTick){
        now, sample->counts[0], sample->counts[1], cmd.speed_mps, cmd.yaw_rate_rad_s, left, right,
        m->received.sequence, m->has_sequence ? (uint16_t)(now - m->received_ms) : UINT16_MAX,
        (uint8_t)cmd.mode, flags, m->lock_frames, (uint8_t)nav.wheels.fault, (uint16_t)(now - latest.time_ms),
        (uint16_t)shadow_report.missed, nav.odometry.pose.heading_rad, nav.safe_speed_mps, shadow_report.gaps
    };
    gap_pending = false;
    shadow_report.ticks = index + 1u;
    next_tick += SHADOW_PERIOD;
    if (cmd.mode == BODY_FAULT || nav.wheels.fault != WHEEL_FAULT_NONE) {
        shadow_abort(SHADOW_SENSOR, now);
    } else if (done) {
        neutral();
        nav_active = false;
        shadow_report.nav_done = 1u;
    }
}

void shadow_clock(uint32_t now, const WheelEncoders *encoders)
{
    if (!shadow_report.ready) return;
    if (shadow_stop) {
        shadow_abort(SHADOW_MANUAL, now);
        return;
    }
    if (!shadow_frames.count) {
        if (now - shadow_report.start_ms >= SHADOW_IDLE_TIMEOUT) shadow_abort(SHADOW_EMPTY, now);
        return;
    }
    if (now - shadow_report.first_ms >= 11000u) {
        shadow_abort(SHADOW_TIMING, now);
        return;
    }
    if (!watch_step(now)) {
        ++shadow_report.tick_late;
        shadow_abort(SHADOW_TIMING, now);
        return;
    }
    if (shadow_report.nav_done && now - shadow_report.latest_ms >= SHADOW_TAIL) {
        shadow_abort(SHADOW_FINISHED, now);
        return;
    }
    if (!start_pending && (!nav_active || now - start_nav < (next_tick - start_nav))) return;
    if ((nav_active && now != next_tick) || (start_pending && now - shadow_report.first_ms > 1u)) {
        ++shadow_report.tick_late;
        shadow_abort(SHADOW_TIMING, now);
        return;
    }
#if NRF_SHADOW_SENSORS
    if (!encoders || !encoders->valid || encoders->time_ms != now || !shadow_report.imu_samples ||
        now - latest.time_ms > ODOM_SENSOR_SKEW_MS || latest.imu.saturated) {
        shadow_abort(SHADOW_SENSOR, now);
        return;
    }
#else
    (void)encoders;
    const WheelEncoders fixed = {.time_ms = now, .valid = true};
    encoders = &fixed;
    latest = (TimedImu){.imu = {.accel_mps2 = {0.0f, 0.0f, 9.80665f}}, .time_ms = now};
#endif
    if (start_pending) {
        if (!activate(now, encoders)) shadow_abort(SHADOW_SENSOR, now);
    } else {
        control(now, encoders);
    }
}
