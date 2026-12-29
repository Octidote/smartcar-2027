#include "wheel_drive.h"

#include "params.h"

#include <math.h>

static bool positive(float value)
{
    return isfinite(value) && value > 0.0f;
}

static bool valid_config(const WheelDriveConfig *config)
{
    if (!positive(config->forward_scale) || !positive(config->yaw_arm_m) ||
        !positive(config->max_wheel_mps) || !positive(config->max_feedback_mps) ||
        config->max_feedback_mps < config->max_wheel_mps ||
        !positive(config->max_effort) || config->max_effort > 1.0f ||
        !positive(config->wheel_accel_mps2) ||
        (config->reverse_timeout_ms != 0u && (config->reverse_timeout_ms < WHEEL_REVERSE_TIMEOUT_MS ||
                                            config->reverse_timeout_ms > WHEEL_MAX_REVERSE_TIMEOUT_MS))) {
        return false;
    }
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        const WheelCalibration *c = &config->calibration[i];
        if (!positive(c->meters_per_count) ||
            (c->encoder_polarity != 1 && c->encoder_polarity != -1) ||
            !(c->static_effort >= 0.0f && c->static_effort < config->max_effort) ||
            !positive(c->speed_feedforward) || !positive(c->kp) || !positive(c->ki)) {
            return false;
        }
    }
    return true;
}

static bool sample_wheels(WheelDrive *drive, const WheelEncoders *sample, uint32_t now_ms,
                          WheelTravel *travel)
{
    const uint32_t elapsed_ms = sample->time_ms - drive->last_sample.time_ms;
    if (!sample->valid || now_ms - sample->time_ms > WHEEL_SAMPLE_MAX_AGE_MS ||
        elapsed_ms == 0 || elapsed_ms > CONTROL_MAX_INTERVAL_MS) {
        return false;
    }
    const float dt = (float)elapsed_ms * 0.001f;
    const float weight = dt / (WHEEL_SPEED_FILTER_S + dt);
    WheelTravel next = {.time_ms = sample->time_ms, .elapsed_ms = elapsed_ms};
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        const WheelCalibration *c = &drive->config.calibration[i];
        const uint32_t delta = sample->counts[i] - drive->last_sample.counts[i];
        const int64_t signed_delta = delta <= INT32_MAX
            ? (int64_t)delta : (int64_t)delta - (INT64_C(1) << 32);
        const float distance = (float)signed_delta * c->meters_per_count;
        const float max_distance = drive->config.max_feedback_mps * dt + c->meters_per_count;
        if (delta == (UINT32_C(1) << 31) || !isfinite(distance) || fabsf(distance) > max_distance) {
            return false;
        }
        next.travel_m[i] = distance * (float)c->encoder_polarity;
        if (!isfinite(next.travel_m[i] / dt)) {
            return false;
        }
    }
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        WheelLoop *wheel = &drive->wheel[i];
        wheel->sample_travel_m = next.travel_m[i];
        wheel->speed_mps += weight * (wheel->sample_travel_m / dt - wheel->speed_mps);
    }
    drive->last_sample = *sample;
    drive->elapsed_ms = elapsed_ms;
    *travel = next;
    return true;
}

static int direction(float value)
{
    return (value > 0.0f) - (value < 0.0f);
}

static void clear_progress_timer(WheelLoop *wheel)
{
    wheel->requested_travel_without_progress_m = 0.0f;
    wheel->no_progress_ms = 0;
#if defined(RT1186_INTERLOCK_C) && (defined(RT1186_POWERED_NAVIGATION) || defined(RT1186_WHEEL_LOOP_BENCH))
    wheel->peer_travel_m = 0.0f;
#endif
}

static void clear_request(WheelLoop *wheel)
{
    wheel->target_mps = 0.0f;
    wheel->integral = 0.0f;
    wheel->stall_ms = 0;
    clear_progress_timer(wheel);
    wheel->travel_behind_furthest_m = 0.0f;
    wheel->coasting_to_lower_target = false;
}

static void gate(void *context, bool enabled)
{
    WheelDrive *drive = context;
    drive->board.set_gate_request(drive->board.context, enabled);
}

static void heartbeat(void *context, bool level)
{
    WheelDrive *drive = context;
    drive->board.set_heartbeat(drive->board.context, level);
}

static bool apply_effort(WheelDrive *drive, const float effort[WHEEL_COUNT])
{
    if (!drive->board.set_effort(drive->board.context, effort[WHEEL_LEFT], effort[WHEEL_RIGHT])) {
        if (drive->fault == WHEEL_FAULT_NONE) {
            drive->fault = WHEEL_FAULT_OUTPUT;
        }
        return false;
    }
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        if (effort[i] != 0.0f) {
            drive->wheel[i].last_direction = direction(effort[i]);
            drive->wheel[i].last_drive_ms = drive->now_ms;
        }
    }
    return true;
}

static bool neutral(WheelDrive *drive)
{
    drive->coasting_to_lower_targets = false;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        clear_request(&drive->wheel[i]);
    }
    const float zero[WHEEL_COUNT] = {0.0f, 0.0f};
    return apply_effort(drive, zero);
}

static float wheel_effort(WheelLoop *wheel, const WheelCalibration *c,
                         float desired, float target, float limit, float dt)
{
    const int sign = direction(desired);
    if (sign == 0) {
        clear_request(wheel);
        return 0.0f;
    }
    if (sign != direction(wheel->target_mps)) {
        clear_request(wheel);
    }
    const float previous_target = fabsf(wheel->target_mps);
    wheel->target_mps = (float)sign * target;
    const float error = fabsf(wheel->target_mps) - (float)sign * wheel->speed_mps;
    if (error < 0.0f && (target < previous_target || wheel->coasting_to_lower_target)) {
        /* A new, lower cap calls for coasting when already above the target.
         * Stored positive effort must not propel the wheel through this step. */
        wheel->integral = fminf(wheel->integral, 0.0f);
        wheel->coasting_to_lower_target = true;
        return 0.0f;
    }
    wheel->coasting_to_lower_target = false;
    const float base = c->static_effort + c->speed_feedforward * fabsf(wheel->target_mps) + c->kp * error;
    const float proposed = fminf(limit, fmaxf(-limit, wheel->integral + c->ki * dt * error));
    if ((base + proposed >= 0.0f || error > 0.0f) &&
        (base + proposed <= limit || error < 0.0f)) {
        wheel->integral = proposed;
    }
    return (float)sign * fminf(limit, fmaxf(0.0f, base + wheel->integral));
}

#if defined(RT1186_INTERLOCK_C) && (defined(RT1186_POWERED_NAVIGATION) || defined(RT1186_WHEEL_LOOP_BENCH))
/* A disconnected side can pull a two-wheel fixture round well before the
 * general stall timer expires. Require genuine effort and net travel on
 * the peer; don't count chatter, a pivot around a stopped wheel or coasting. */
static bool paired_progress(WheelDrive *drive, const float effort[WHEEL_COUNT])
{
    enum { ASYMMETRIC_MS = 60, PEER_COUNTS = 4 };
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        const unsigned j = i == WHEEL_LEFT ? WHEEL_RIGHT : WHEEL_LEFT;
        WheelLoop *lag = &drive->wheel[i];
        const WheelLoop *peer = &drive->wheel[j];
        const int sign = direction(effort[j]);
        if (!lag->no_progress_ms || !sign || peer->last_direction != sign) {
            lag->peer_travel_m = 0.0f;
            continue;
        }
        lag->peer_travel_m += (float)sign * peer->sample_travel_m;
        if (lag->no_progress_ms >= ASYMMETRIC_MS &&
            lag->requested_travel_without_progress_m >=
                WHEEL_NO_PROGRESS_COUNTS * drive->config.calibration[i].meters_per_count &&
            lag->peer_travel_m >= PEER_COUNTS * drive->config.calibration[j].meters_per_count) {
            drive->fault = i == WHEEL_LEFT ? WHEEL_FAULT_LEFT_STALL : WHEEL_FAULT_RIGHT_STALL;
            return false;
        }
    }
    return true;
}
#endif

static bool track_targets(WheelDrive *drive, float left_mps, float right_mps)
{
    if (left_mps == 0.0f && right_mps == 0.0f) {
        drive->reverse_wait_ms = 0;
        for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
            drive->wheel[i].wrong_direction_ms = 0;
        }
        return neutral(drive);
    }
    const WheelDriveConfig *c = &drive->config;
    float target[WHEEL_COUNT] = {left_mps, right_mps};
    if (!isfinite(target[WHEEL_LEFT]) || !isfinite(target[WHEEL_RIGHT])) {
        drive->fault = WHEEL_FAULT_OUTPUT;
        return false;
    }
    const float peak = fmaxf(fabsf(target[WHEEL_LEFT]), fabsf(target[WHEEL_RIGHT]));
    if (peak > c->max_wheel_mps) {
        const float scale = c->max_wheel_mps / peak;
        target[WHEEL_LEFT] *= scale;
        target[WHEEL_RIGHT] *= scale;
    }

    bool coast = false;
    const float dt = (float)drive->elapsed_ms * 0.001f;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        const int sign = direction(target[i]);
        WheelLoop *wheel = &drive->wheel[i];
        const bool moving_against_target = (float)sign * wheel->speed_mps < -WHEEL_REVERSE_SPEED_MPS;
        /* Opposite travel while changing the commanded sign is normal coasting.
         * Opposite travel after effort in the requested direction is a fault. */
        if (moving_against_target && wheel->last_direction == sign) {
            wheel->wrong_direction_ms += drive->elapsed_ms;
            if (wheel->wrong_direction_ms >= WHEEL_WRONG_DIRECTION_MS) {
                drive->fault = i == WHEEL_LEFT ? WHEEL_FAULT_LEFT_WRONG_DIRECTION : WHEEL_FAULT_RIGHT_WRONG_DIRECTION;
                return false;
            }
        } else {
            wheel->wrong_direction_ms = 0;
        }
        const bool reversing = sign != 0 && wheel->last_direction == -sign;
        /* A fresh rebound can still be hidden by the speed filter. Check the
         * latest encoder interval as well before changing motor direction. */
        const bool fresh_opposite_travel = (float)sign * wheel->sample_travel_m / dt < -WHEEL_REVERSE_SPEED_MPS;
        coast = coast || (sign != 0 &&
            (moving_against_target || (reversing && (fresh_opposite_travel ||
                drive->now_ms - wheel->last_drive_ms < WHEEL_REVERSE_DELAY_MS))));
    }
    if (coast) {
        drive->reverse_wait_ms += drive->elapsed_ms;
        const uint32_t timeout_ms = c->reverse_timeout_ms != 0u ? c->reverse_timeout_ms : WHEEL_REVERSE_TIMEOUT_MS;
        if (drive->reverse_wait_ms >= timeout_ms) {
            drive->fault = WHEEL_FAULT_REVERSE_TIMEOUT;
            return false;
        }
        return neutral(drive);
    }
    drive->reverse_wait_ms = 0;

    const int travel_sign = direction(target[WHEEL_LEFT]);
    bool nonincreasing = travel_sign != 0 && travel_sign == direction(target[WHEEL_RIGHT]);
    bool both_reduced = true;
    bool overspeed[WHEEL_COUNT];
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        const WheelLoop *wheel = &drive->wheel[i];
        const float requested = (float)travel_sign * target[i];
        const float previous = (float)travel_sign * wheel->target_mps;
        nonincreasing = nonincreasing && requested <= previous;
        both_reduced = both_reduced && requested < previous;
        overspeed[i] = (float)travel_sign * wheel->speed_mps > requested;
    }
    drive->coasting_to_lower_targets = nonincreasing &&
        (both_reduced || drive->coasting_to_lower_targets) && (overspeed[WHEEL_LEFT] || overspeed[WHEEL_RIGHT]);
    if (drive->coasting_to_lower_targets) {
        /* A common slowdown should not keep driving the slower side against a coasting wheel. */
        for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
            WheelLoop *wheel = &drive->wheel[i];
            wheel->target_mps = target[i];
            wheel->integral = fminf(wheel->integral, 0.0f);
            wheel->stall_ms = 0;
            clear_progress_timer(wheel);
            wheel->travel_behind_furthest_m = 0.0f;
            wheel->coasting_to_lower_target = overspeed[i];
        }
        const float zero[WHEEL_COUNT] = {0.0f, 0.0f};
        return apply_effort(drive, zero);
    }

    const float accel_step = c->wheel_accel_mps2 * dt;
    float start[WHEEL_COUNT], increase[WHEEL_COUNT];
    float peak_increase = 0.0f;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        const float magnitude = fabsf(target[i]);
        start[i] = direction(target[i]) == direction(drive->wheel[i].target_mps)
            ? fminf(magnitude, fabsf(drive->wheel[i].target_mps)) : 0.0f;
        increase[i] = magnitude - start[i];
        peak_increase = fmaxf(peak_increase, increase[i]);
    }
    /* Use the same progress for both increases so a launch preserves its
     * requested curvature. Reductions take effect in the current tick. */
    const float progress = peak_increase > accel_step ? accel_step / peak_increase : 1.0f;
    float effort[WHEEL_COUNT];
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        WheelLoop *wheel = &drive->wheel[i];
        effort[i] = wheel_effort(wheel, &c->calibration[i], target[i], start[i] + increase[i] * progress,
                                 c->max_effort, dt);
        const float speed_target = fabsf(wheel->target_mps);
        if (speed_target >= WHEEL_STALL_TARGET_MPS &&
            (float)direction(wheel->target_mps) * wheel->speed_mps < WHEEL_STALL_FEEDBACK_MPS &&
            fabsf(effort[i]) >= WHEEL_STALL_EFFORT_FRACTION * c->max_effort) {
            wheel->stall_ms += drive->elapsed_ms;
        } else {
            wheel->stall_ms = 0;
        }
        /* A return to a previous position can be an encoder jitter pair.
         * Reset the timer only when deliberate effort reaches a new position. */
        const int effort_sign = direction(effort[i]);
        if (effort_sign != 0 && effort_sign == wheel->last_direction) {
            const float remaining = wheel->travel_behind_furthest_m - (float)effort_sign * wheel->sample_travel_m;
            wheel->travel_behind_furthest_m = fmaxf(remaining, 0.0f);
            if (remaining < -0.5f * c->calibration[i].meters_per_count) {
                clear_progress_timer(wheel);
            } else {
                wheel->no_progress_ms += drive->elapsed_ms;
                wheel->requested_travel_without_progress_m += speed_target * dt;
            }
        } else {
            clear_progress_timer(wheel);
            wheel->travel_behind_furthest_m = 0.0f;
        }
        if (wheel->stall_ms >= WHEEL_STALL_TIMEOUT_MS ||
            (wheel->no_progress_ms >= WHEEL_STALL_TIMEOUT_MS &&
             wheel->requested_travel_without_progress_m >=
                 WHEEL_NO_PROGRESS_COUNTS * c->calibration[i].meters_per_count)) {
            drive->fault = i == WHEEL_LEFT ? WHEEL_FAULT_LEFT_STALL : WHEEL_FAULT_RIGHT_STALL;
            return false;
        }
    }
#if defined(RT1186_INTERLOCK_C) && (defined(RT1186_POWERED_NAVIGATION) || defined(RT1186_WHEEL_LOOP_BENCH))
    if (!paired_progress(drive, effort)) {
        return false;
    }
#endif
    return apply_effort(drive, effort);
}

static bool set_motion(void *context, float speed_mps, float yaw_rate_rad_s)
{
    WheelDrive *drive = context;
    if (speed_mps == 0.0f && yaw_rate_rad_s == 0.0f) {
        return track_targets(drive, 0.0f, 0.0f);
    }
    const float speed = drive->config.forward_scale * speed_mps;
    const float yaw = drive->config.yaw_arm_m * yaw_rate_rad_s;
    return track_targets(drive, speed - yaw, speed + yaw);
}

bool wheel_drive_init(WheelDrive *drive, const WheelDriveConfig *config, const WheelBoard *board,
                      const WheelEncoders *baseline, uint32_t session, uint32_t now_ms)
{
    *drive = (WheelDrive){.config = *config, .board = *board, .last_sample = *baseline, .now_ms = now_ms};
    if (!valid_config(config)) {
        drive->fault = WHEEL_FAULT_CONFIG;
    } else if (!baseline->valid || now_ms - baseline->time_ms > WHEEL_SAMPLE_MAX_AGE_MS) {
        drive->fault = WHEEL_FAULT_ENCODER;
    }
    const DriveOutputs output = {drive, gate, set_motion, heartbeat};
    drive_control_init(&drive->drive, &output, session, now_ms);
    return drive->fault == WHEEL_FAULT_NONE;
}

bool wheel_drive_observe(WheelDrive *drive, const WheelEncoders *sample,
                         uint32_t now_ms, WheelTravel *travel)
{
    drive->now_ms = now_ms;
    if (drive->fault == WHEEL_FAULT_NONE && (drive->observed || !sample_wheels(drive, sample, now_ms, travel))) {
        drive->fault = WHEEL_FAULT_ENCODER;
    }
    drive->observed = drive->fault == WHEEL_FAULT_NONE;
    return drive->observed;
}

BodyCommand wheel_drive_commit(WheelDrive *drive, const BodyInputs *inputs, uint32_t now_ms)
{
    if (!inputs->stop_requested && drive->fault == WHEEL_FAULT_NONE &&
        (!drive->observed || drive->now_ms != now_ms)) {
        drive->fault = WHEEL_FAULT_ENCODER;
    }
    drive->observed = false;
    BodyInputs guarded_inputs = *inputs;
    guarded_inputs.drivetrain_healthy = inputs->drivetrain_healthy && drive->fault == WHEEL_FAULT_NONE;
    return drive_control_tick(&drive->drive, &guarded_inputs, now_ms);
}

BodyCommand wheel_drive_tick(WheelDrive *drive, const BodyInputs *inputs,
                             const WheelEncoders *sample, uint32_t now_ms)
{
    if (!inputs->stop_requested) {
        WheelTravel travel;
        (void)wheel_drive_observe(drive, sample, now_ms, &travel);
    }
    return wheel_drive_commit(drive, inputs, now_ms);
}

bool wheel_drive_track(WheelDrive *drive, const WheelEncoders *sample, float left_mps,
                       float right_mps, uint32_t now_ms)
{
    WheelTravel travel;
    const bool sampled = wheel_drive_observe(drive, sample, now_ms, &travel);
    drive->observed = false;
    if (sampled && track_targets(drive, left_mps, right_mps)) {
        return true;
    }
    gate(drive, false);
    (void)neutral(drive);
    return false;
}
