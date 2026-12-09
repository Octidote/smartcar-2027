#include "rt1186_wheel_loop_bench.h"

#include "params.h"
#include "rt1186_wheel_bench.h"

enum { LOOP_TRACE_CAPACITY = WHEEL_BENCH_LOOP_LIMIT_MS * 1000 / CTRL_TASK_US };
static const uint32_t trace_magic = 0x314c4857u; /* WHL1, little endian. */

typedef struct {
    uint32_t time_ms;
    uint32_t counts[WHEEL_COUNT];
    float speed_mps[WHEEL_COUNT];
    float target_mps[WHEEL_COUNT];
    float effort[WHEEL_COUNT];
} WheelLoopSample;

_Static_assert(sizeof(WheelLoopSample) == 36, "Wheel trace decoder requires the wire row size");

/* The count is committed after the row so a halted debugger can read a partial run. */
static volatile struct {
    uint32_t magic, count, end_ms, guard, wheel_fault;
    WheelLoopSample samples[LOOP_TRACE_CAPACITY];
} rt1186_wheel_loop_log;

_Static_assert(sizeof(rt1186_wheel_loop_log) == 20u + 36u * LOOP_TRACE_CAPACITY,
               "Wheel trace decoder requires the wire header size");

static WheelDrive loop;
static float effort[WHEEL_COUNT];

static const WheelDriveConfig calibration = {
    .calibration = {
        {.meters_per_count = WHEEL_LOOP_LEFT_METERS_PER_COUNT, .encoder_polarity = WHEEL_LOOP_LEFT_ENCODER_POLARITY,
         .static_effort = WHEEL_LOOP_LEFT_STATIC_EFFORT, .speed_feedforward = WHEEL_LOOP_LEFT_SPEED_FEEDFORWARD,
         .kp = WHEEL_LOOP_LEFT_KP, .ki = WHEEL_LOOP_LEFT_KI},
        {.meters_per_count = WHEEL_LOOP_RIGHT_METERS_PER_COUNT, .encoder_polarity = WHEEL_LOOP_RIGHT_ENCODER_POLARITY,
         .static_effort = WHEEL_LOOP_RIGHT_STATIC_EFFORT, .speed_feedforward = WHEEL_LOOP_RIGHT_SPEED_FEEDFORWARD,
         .kp = WHEEL_LOOP_RIGHT_KP, .ki = WHEEL_LOOP_RIGHT_KI},
    },
    /* This fixture supplies direct wheel speeds, so it does not use body kinematics. */
    .forward_scale = 1.0f, .yaw_arm_m = 1.0f, .max_wheel_mps = WHEEL_LOOP_TARGET_MPS,
    .max_feedback_mps = 0.45f, .max_effort = WHEEL_LOOP_MAX_EFFORT, .wheel_accel_mps2 = 0.40f,
};

static bool set_effort(void *context, float left, float right)
{
    (void)context;
    /* Both direction pins are already fixed with the gate off. */
    if (!rt1186_wheel_bench_set_effort(left * (float)WHEEL_STEP_LEFT_SIGN, right * (float)WHEEL_STEP_RIGHT_SIGN)) {
        return false;
    }
    effort[WHEEL_LEFT] = left;
    effort[WHEEL_RIGHT] = right;
    return true;
}

static void ignore_heartbeat(void *context, bool level)
{
    (void)context;
    (void)level;
}

bool rt1186_wheel_loop_prepare(const WheelEncoders *baseline, uint32_t now_ms,
                              void (*set_gate)(void *context, bool enabled))
{
    rt1186_wheel_loop_log.magic = trace_magic;
    const WheelBoard board = {.set_gate_request = set_gate, .set_effort = set_effort,
                              .set_heartbeat = ignore_heartbeat};
    if (!wheel_drive_init(&loop, &calibration, &board, baseline, 1u, now_ms)) {
        return false;
    }
    rt1186_wheel_bench_set_forward((WHEEL_STEP_LEFT_SIGN > 0) == WHEEL_LOOP_LEFT_DIR_HIGH,
                                  (WHEEL_STEP_RIGHT_SIGN > 0) == WHEEL_LOOP_RIGHT_DIR_HIGH);
    return true;
}

bool rt1186_wheel_loop_tick(const WheelEncoders *encoders, uint32_t now_ms)
{
    const bool ok = wheel_drive_track(&loop, encoders, WHEEL_LOOP_TARGET_MPS * (float)WHEEL_STEP_LEFT_SIGN,
                                      WHEEL_LOOP_TARGET_MPS * (float)WHEEL_STEP_RIGHT_SIGN, now_ms);
    const uint32_t index = rt1186_wheel_loop_log.count;
    if (index < LOOP_TRACE_CAPACITY) {
        const WheelLoopSample sample = {.time_ms = now_ms,
            .counts = {encoders->counts[WHEEL_LEFT], encoders->counts[WHEEL_RIGHT]},
            .speed_mps = {loop.wheel[WHEEL_LEFT].speed_mps, loop.wheel[WHEEL_RIGHT].speed_mps},
            .target_mps = {loop.wheel[WHEEL_LEFT].target_mps, loop.wheel[WHEEL_RIGHT].target_mps},
            .effort = {effort[WHEEL_LEFT], effort[WHEEL_RIGHT]},
        };
        rt1186_wheel_loop_log.samples[index] = sample;
        rt1186_wheel_loop_log.count = index + 1u;
    }
    return ok;
}

void rt1186_wheel_loop_finish(uint32_t guard, uint32_t now_ms)
{
    rt1186_wheel_loop_log.magic = trace_magic;
    rt1186_wheel_loop_log.guard = guard;
    rt1186_wheel_loop_log.wheel_fault = (uint32_t)loop.fault;
    rt1186_wheel_loop_log.end_ms = now_ms;
}
