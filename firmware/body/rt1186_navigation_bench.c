#include "rt1186_navigation_bench.h"

static BodyNavigation navigation;
static bool active;
static uint32_t head_uart_errors;
static uint32_t head_bad_candidates;
static uint32_t head_rejected_frames;
volatile NavigationTrace rt1186_navigation_trace;

#if defined(RT1186_INTERLOCK_C) && defined(RT1186_POWERED_NAVIGATION)
/* C fixture only. UART and SysTick run at the same priority. The higher
 * priority power ISR can only revoke outputs, never restore the link. */
enum { LINK_QUIET_MS = 20, LINK_AGE_MS = 60 };
_Static_assert(RT1186_BENCH_HEAD_TRANSPORT_MS + RT1186_BENCH_HEAD_UNCERTAINTY_MS < LINK_AGE_MS,
               "No age budget left for the head sample");
static bool link_armed;
static bool link_tripped;

static void break_link(void)
{
    body_mission_head_link_error(&navigation.wheels.drive.mission);
    if (link_armed) {
        link_tripped = true;
    }
}

static void expire_link(uint32_t now_ms)
{
    const BodyMission *m = &navigation.wheels.drive.mission;
    if (m->recent_frame) {
        const uint32_t silence = now_ms - m->received_ms;
        if (silence >= LINK_QUIET_MS ||
            silence + m->received.sample_age_ms + m->head_transport_bound_ms >= LINK_AGE_MS) {
            break_link();
        }
    }
}

bool rt1186_navigation_bench_wheel_fault(void)
{
    return navigation.wheels.fault != WHEEL_FAULT_NONE;
}

void rt1186_navigation_bench_arm_link(void)
{
    link_armed = true;
}

NavHeadStatus rt1186_navigation_bench_head_status(uint32_t now_ms)
{
    expire_link(now_ms);
    if (link_tripped) {
        return NAV_HEAD_TRIPPED;
    }
    const BodyMission *m = &navigation.wheels.drive.mission;
    return m->recent_frame && m->lock_frames >= HEAD_LOCK_FRAMES ? NAV_HEAD_LOCKED : NAV_HEAD_WAIT;
}
#endif

/* The navigation tick captures setpoints before the target applies its hardware guards. */
static volatile struct {
    BodyCommand command;
    FieldPose pose;
    OdometryStatus odometry;
    WheelFault wheel_fault;
    float permitted_speed_mps;
    float head_to_body_now_rad;
    float effort[WHEEL_COUNT];
    uint32_t tick_count;
    bool gate_request;
    bool heartbeat;
    bool head_reference_valid;
} navigation_bench;

/* The build profile supplies the whole set. Defaults are for the fixed bench fixture. */
#ifndef RT1186_ODOM_LEFT_METERS_PER_COUNT
#define RT1186_ODOM_LEFT_METERS_PER_COUNT 0.0003927f
#define RT1186_ODOM_RIGHT_METERS_PER_COUNT 0.0003927f
#define RT1186_ODOM_LEFT_ENCODER_POLARITY 1
#define RT1186_ODOM_RIGHT_ENCODER_POLARITY 1
#define RT1186_ODOM_FORWARD_SCALE 0.935f
#define RT1186_ODOM_YAW_ARM_M 0.036f
#define RT1186_ODOM_GYRO_BIAS_X_RAD_S 0.0f
#define RT1186_ODOM_GYRO_BIAS_Y_RAD_S 0.0f
#define RT1186_ODOM_GYRO_BIAS_Z_RAD_S 0.0f
#define RT1186_ODOM_GYRO_RATE_ERROR_RAD_S 0.004f
#define RT1186_ODOM_GYRO_SCALE_ERROR 0.02f
#define RT1186_ODOM_DISTANCE_ERROR_PER_M 0.04f
#define RT1186_ODOM_RESIDUAL_DRIFT_MPS 0.002f
#define RT1186_ODOM_MAX_POSITION_ERROR_M 0.35f
#define RT1186_ODOM_MAX_HEADING_ERROR_RAD 0.25f
#define RT1186_ODOM_START_X_M 0.65f
#define RT1186_ODOM_START_Y_M 0.65f
#define RT1186_ODOM_START_HEADING_RAD 0.0f
#define RT1186_ODOM_START_POSITION_ERROR_M 0.01f
#define RT1186_ODOM_START_HEADING_ERROR_RAD 0.01f
#endif
#ifndef RT1186_ODOM_LATERAL_ERROR_PER_M
#define RT1186_ODOM_LATERAL_ERROR_PER_M 0.0f
#endif
#ifndef RT1186_ODOM_CONSTANT_GYRO_SCALE
#define RT1186_ODOM_CONSTANT_GYRO_SCALE 0
#endif
#ifndef RT1186_ODOM_CONSTANT_WHEEL_SCALE_ERROR
#define RT1186_ODOM_CONSTANT_WHEEL_SCALE_ERROR 0.0f
#endif
#ifndef RT1186_ODOM_BOUND_GYRO_RATE_BY_DISPLACEMENT
#define RT1186_ODOM_BOUND_GYRO_RATE_BY_DISPLACEMENT 0
#endif
#ifndef RT1186_BENCH_REVERSE_TIMEOUT_MS
#define RT1186_BENCH_REVERSE_TIMEOUT_MS 0u
#endif

static const WheelDriveConfig wheels = {
#if defined(RT1186_POWERED_NAVIGATION)
    .calibration = {{RT1186_ODOM_LEFT_METERS_PER_COUNT, RT1186_ODOM_LEFT_ENCODER_POLARITY,
                     WHEEL_LOOP_LEFT_STATIC_EFFORT, WHEEL_LOOP_LEFT_SPEED_FEEDFORWARD, WHEEL_LOOP_LEFT_KP, WHEEL_LOOP_LEFT_KI},
                    {RT1186_ODOM_RIGHT_METERS_PER_COUNT, RT1186_ODOM_RIGHT_ENCODER_POLARITY,
                     WHEEL_LOOP_RIGHT_STATIC_EFFORT, WHEEL_LOOP_RIGHT_SPEED_FEEDFORWARD, WHEEL_LOOP_RIGHT_KP, WHEEL_LOOP_RIGHT_KI}},
    .forward_scale = RT1186_ODOM_FORWARD_SCALE, .yaw_arm_m = RT1186_ODOM_YAW_ARM_M, .max_wheel_mps = WHEEL_LOOP_TARGET_MPS,
    .max_feedback_mps = 0.45f, .max_effort = WHEEL_LOOP_MAX_EFFORT, .wheel_accel_mps2 = 0.40f,
    .reverse_timeout_ms = RT1186_BENCH_REVERSE_TIMEOUT_MS,
#else
    .calibration = {{RT1186_ODOM_LEFT_METERS_PER_COUNT, RT1186_ODOM_LEFT_ENCODER_POLARITY, 0.12f, 0.80f, 0.7f, 1.2f},
                    {RT1186_ODOM_RIGHT_METERS_PER_COUNT, RT1186_ODOM_RIGHT_ENCODER_POLARITY, 0.12f, 0.80f, 0.7f, 1.2f}},
    .forward_scale = RT1186_ODOM_FORWARD_SCALE, .yaw_arm_m = RT1186_ODOM_YAW_ARM_M, .max_wheel_mps = 0.35f,
    .max_feedback_mps = 1.0f, .max_effort = 0.5f, .wheel_accel_mps2 = 0.8f,
#endif
};

static const NavigationConfig config = {
    .field = {.width_m = RT1186_BENCH_FIELD_WIDTH_M, .length_m = RT1186_BENCH_FIELD_LENGTH_M,
              .footprint_m = RT1186_BENCH_FOOTPRINT_M,
              .position_margin_m = RT1186_BENCH_POSITION_MARGIN_M + RT1186_BENCH_BOUNDARY_MARGIN_M,
              .stop_latency_s = RT1186_BENCH_STOP_LATENCY_S, .brake_mps2 = RT1186_BENCH_BRAKE_MPS2,
              .max_speed_mps = RT1186_BENCH_MAX_SPEED_MPS},
    .odometry = {.gyro_bias_rad_s = {RT1186_ODOM_GYRO_BIAS_X_RAD_S, RT1186_ODOM_GYRO_BIAS_Y_RAD_S,
                                     RT1186_ODOM_GYRO_BIAS_Z_RAD_S},
                 .gyro_rate_error_rad_s = RT1186_ODOM_GYRO_RATE_ERROR_RAD_S, .gyro_scale_error = RT1186_ODOM_GYRO_SCALE_ERROR,
                 .distance_error_per_m = RT1186_ODOM_DISTANCE_ERROR_PER_M, .residual_drift_mps = RT1186_ODOM_RESIDUAL_DRIFT_MPS,
                 .slip_disagreement_rad_s = 0.40f, .slip_drift_mps = 0.03f,
                 .max_position_error_m = RT1186_ODOM_MAX_POSITION_ERROR_M,
                 .max_heading_error_rad = RT1186_ODOM_MAX_HEADING_ERROR_RAD,
                 .lateral_error_per_m = RT1186_ODOM_LATERAL_ERROR_PER_M,
                 .constant_gyro_scale = RT1186_ODOM_CONSTANT_GYRO_SCALE != 0,
                 .constant_wheel_scale_error = RT1186_ODOM_CONSTANT_WHEEL_SCALE_ERROR,
                 .bound_gyro_rate_by_displacement = RT1186_ODOM_BOUND_GYRO_RATE_BY_DISPLACEMENT != 0},
    .speed_error_mps = 0.02f,
    /* D1 is aligned with +X. At 115200 8N1, 16 bytes take about 1.4 ms on the wire. */
    .head_timing = {.use_history = true, .head_to_body_yaw_rad = RT1186_BENCH_HEAD_MOUNT_YAW_RAD,
                    .transport_ms = RT1186_BENCH_HEAD_TRANSPORT_MS,
                    .transport_uncertainty_ms = RT1186_BENCH_HEAD_UNCERTAINTY_MS},
    .approach = {.no_range_mps = RT1186_BENCH_NO_RANGE_MPS, .crossing_mps = RT1186_BENCH_CROSSING_MPS,
                 .range_error_m = RT1186_BENCH_RANGE_ERROR_M, .accel_mps2 = RT1186_BENCH_ACCEL_MPS2,
#ifdef RT1186_BENCH_LIMIT_UNRANGED_TO_CROSSING
                 .limit_unranged_to_crossing = true,
#endif
                },
    .stop_direction_deviation_rad = RT1186_BENCH_STOP_DIRECTION_DEVIATION_RAD,
#if defined(RT1186_SHADOW_INTERIOR_ARC)
    .interior_arc = true,
#endif
#if defined(RT1186_BEARING_ERROR_RAD)
    .bearing_range = {.enabled = true, .use_for_speed = RT1186_BEARING_USE_FOR_SPEED,
        .optical_error_rad = RT1186_BEARING_ERROR_RAD, .optical_offset_m = RT1186_BEARING_OFFSET_M,
        .min_baseline_m = RT1186_BEARING_BASELINE_M, .parallax_margin_rad = RT1186_BEARING_PARALLAX_RAD,
        .max_span_m = RT1186_BEARING_MAX_SPAN_M, .window_ms = RT1186_BEARING_WINDOW_MS},
#endif
};

static void gate(void *context, bool enabled)
{
    (void)context;
    navigation_bench.gate_request = enabled;
}

static bool effort(void *context, float left, float right)
{
    (void)context;
    navigation_bench.effort[WHEEL_LEFT] = left;
    navigation_bench.effort[WHEEL_RIGHT] = right;
    return true;
}

static void heartbeat(void *context, bool high)
{
    (void)context;
    navigation_bench.heartbeat = high;
}

#if defined(RT1186_POWERED_NAVIGATION)
bool rt1186_navigation_bench_gate_requested(void)
{
    return navigation_bench.gate_request;
}

void rt1186_navigation_bench_effort(float output[WHEEL_COUNT])
{
    output[WHEEL_LEFT] = navigation_bench.effort[WHEEL_LEFT];
    output[WHEEL_RIGHT] = navigation_bench.effort[WHEEL_RIGHT];
}
#endif

bool rt1186_navigation_bench_start(const WheelEncoders *encoders, const TimedImu *imu,
                                   uint32_t session, uint32_t now_ms)
{
    const FieldPose fixture = {.x_m = RT1186_ODOM_START_X_M, .y_m = RT1186_ODOM_START_Y_M,
                               .heading_rad = RT1186_ODOM_START_HEADING_RAD,
                               .position_error_m = RT1186_ODOM_START_POSITION_ERROR_M,
                               .heading_error_rad = RT1186_ODOM_START_HEADING_ERROR_RAD};
    const WheelBoard board = {.set_gate_request = gate, .set_effort = effort, .set_heartbeat = heartbeat};
    active = navigation_init(&navigation, &config, &fixture, &wheels, &board, encoders, imu, session, now_ms);
#if defined(RT1186_INTERLOCK_C) && defined(RT1186_POWERED_NAVIGATION)
    link_armed = false;
    link_tripped = false;
#endif
    head_uart_errors = 0u;
    head_bad_candidates = 0u;
    head_rejected_frames = 0u;
    navigation_trace_reset(&rt1186_navigation_trace, session);
    navigation_bench.odometry = navigation.odometry.status;
    navigation_bench.wheel_fault = navigation.wheels.fault;
    return active;
}

void rt1186_navigation_bench_receive(const uint8_t frame[HEAD_FRAME_SIZE], uint32_t received_ms)
{
#if defined(RT1186_INTERLOCK_C) && defined(RT1186_POWERED_NAVIGATION)
    /* A late arrival must not erase evidence of the preceding gap. */
    if (active) {
        expire_link(received_ms);
    }
#endif
    if (active && !body_mission_receive(&navigation.wheels.drive.mission, frame, HEAD_FRAME_SIZE, received_ms)) {
        ++head_rejected_frames;
#if defined(RT1186_INTERLOCK_C) && defined(RT1186_POWERED_NAVIGATION)
        break_link();
#endif
    }
#if defined(RT1186_INTERLOCK_C) && defined(RT1186_POWERED_NAVIGATION)
    if (active) {
        expire_link(received_ms);
    }
#endif
}

void rt1186_navigation_bench_note_bad_candidates(uint32_t bad_candidates)
{
    if (active) {
        head_bad_candidates += bad_candidates;
#if defined(RT1186_INTERLOCK_C) && defined(RT1186_POWERED_NAVIGATION)
        if (bad_candidates != 0u) {
            break_link();
        }
#endif
    }
}

void rt1186_navigation_bench_link_error(void)
{
    if (!active) {
        return;
    }
    ++head_uart_errors;
#if defined(RT1186_INTERLOCK_C) && defined(RT1186_POWERED_NAVIGATION)
    break_link();
#else
    body_mission_head_link_error(&navigation.wheels.drive.mission);
#endif
}

static uint16_t trace_head_age(const BodyMission *mission, uint32_t now_ms)
{
    const uint32_t elapsed = now_ms - mission->received_ms;
    if (!mission->has_sequence || elapsed >= UINT16_MAX) {
        return UINT16_MAX;
    }
    const uint32_t age = elapsed + mission->received.sample_age_ms + config.head_timing.transport_ms +
                         config.head_timing.transport_uncertainty_ms;
    return age < UINT16_MAX ? (uint16_t)age : UINT16_MAX;
}

static void capture_tick(const WheelEncoders *encoders, const BodyInputs *inputs, const BodyCommand *command,
                         uint16_t guard, uint32_t now_ms)
{
    if (rt1186_navigation_trace.header.frozen != 0u) {
        return;
    }
    const BodyMission *mission = &navigation.wheels.drive.mission;
    const uint32_t head_rx_elapsed = now_ms - mission->received_ms;
    const FieldPose *pose = &navigation.odometry.pose;
    const uint16_t flags = (uint16_t)(
        (inputs->start_permitted ? NAV_TRACE_PERMISSION : 0) |
        (inputs->stop_requested ? NAV_TRACE_STOP_INPUT : 0) |
        (inputs->drivetrain_healthy ? NAV_TRACE_HEALTHY : 0) |
        (navigation_bench.gate_request ? NAV_TRACE_GATE_REQUEST : 0) |
        (navigation_bench.heartbeat ? NAV_TRACE_HEARTBEAT : 0) |
        (body_mission_head_current(mission, now_ms) ? NAV_TRACE_HEAD_FRESH : 0) |
        (navigation.head_reference_valid ? NAV_TRACE_REFERENCE_VALID : 0) |
        (command->ranged_approach ? NAV_TRACE_RANGED : 0) |
        (encoders->valid ? NAV_TRACE_ENCODER_VALID : 0) |
        (mission->has_sequence ? NAV_TRACE_HAS_FRAME : 0) |
        (mission->received.detected ? NAV_TRACE_DETECTED : 0) |
        (navigation.estimated_range.valid ? NAV_TRACE_ESTIMATE_VALID : 0) |
        (command->local_range_approach ? NAV_TRACE_ESTIMATE_USED : 0) |
        (navigation.field_overspeed ? NAV_TRACE_FIELD_OVERSPEED : 0));
    const NavigationTraceSample sample = {
        .time_ms = now_ms, .left_count = encoders->counts[WHEEL_LEFT], .right_count = encoders->counts[WHEEL_RIGHT],
        .speed_mps = command->speed_mps, .yaw_rate_rad_s = command->yaw_rate_rad_s,
        .approach_cap_mps = command->approach_cap_mps, .field_cap_mps = navigation.safe_speed_mps,
        .left_speed_mps = navigation.wheels.wheel[WHEEL_LEFT].speed_mps,
        .right_speed_mps = navigation.wheels.wheel[WHEEL_RIGHT].speed_mps,
        .left_target_mps = navigation.wheels.wheel[WHEEL_LEFT].target_mps,
        .right_target_mps = navigation.wheels.wheel[WHEEL_RIGHT].target_mps,
        .left_effort = navigation_bench.effort[WHEEL_LEFT], .right_effort = navigation_bench.effort[WHEEL_RIGHT],
        .x_m = pose->x_m, .y_m = pose->y_m, .heading_rad = pose->heading_rad, .position_error_m = pose->position_error_m,
        .head_sequence = mission->received.sequence, .head_age_ms = trace_head_age(mission, now_ms),
        .range_mm = mission->received.range_mm, .bearing_cdeg = mission->received.bearing_cdeg,
        .mode = (uint8_t)command->mode, .wheel_fault = (uint8_t)navigation.wheels.fault,
        .odometry = (uint8_t)navigation.odometry.status, .head_quality = mission->received.quality,
        .flags = flags, .guard = guard,
        .estimated_range_lower_m = navigation.estimated_range.lower_m,
        .estimated_range_upper_m = navigation.estimated_range.upper_m,
        .head_uart_errors = head_uart_errors,
        .head_rx_age_ms = mission->has_sequence && head_rx_elapsed < UINT16_MAX
                        ? (uint16_t)head_rx_elapsed : UINT16_MAX,
        .head_lock_frames = mission->lock_frames,
        .heading_error_rad = pose->heading_error_rad,
        .x_error_m = navigation.odometry.x_error_m,
        .y_error_m = navigation.odometry.y_error_m,
        .head_bad_candidates = head_bad_candidates,
        .head_rejected_frames = head_rejected_frames,
        .head_to_body_now_rad = navigation.head_to_body_now_rad,
        .steering_bias_rad = navigation.steering_bias_rad,
    };
    navigation_trace_append(&rt1186_navigation_trace, &sample);
}

bool rt1186_navigation_bench_tick(const WheelEncoders *encoders, const TimedImu *imu,
                                  bool permit, bool stop, bool healthy, uint16_t guard, uint32_t now_ms)
{
    const BodyInputs inputs = {.start_permitted = permit, .stop_requested = stop, .drivetrain_healthy = healthy,
                               .reference_valid = true, .speed_ceiling_mps = config.field.max_speed_mps};
    const BodyCommand command = navigation_tick(&navigation, &inputs, encoders, imu, now_ms);
    navigation_bench.command = command;
    navigation_bench.pose = navigation.odometry.pose;
    navigation_bench.odometry = navigation.odometry.status;
    navigation_bench.wheel_fault = navigation.wheels.fault;
    navigation_bench.permitted_speed_mps = navigation.safe_speed_mps;
    navigation_bench.head_to_body_now_rad = navigation.head_to_body_now_rad;
    navigation_bench.head_reference_valid = navigation.head_reference_valid;
    ++navigation_bench.tick_count;
    capture_tick(encoders, &inputs, &command, guard, now_ms);
    return navigation_bench.heartbeat;
}
