#include "navigation.h"

#include <math.h>

#define TWO_PI_F 6.28318530717958647692f
#define CENTIDEG_TO_RAD (TWO_PI_F / 36000.0f)

enum { HEADING_MAX_GAP_MS = 2 * CTRL_TASK_US / 1000 };
#define HEAD_TIMING_YAW_LIMIT_RAD 0.12f

static unsigned heading_index(const BodyNavigation *nav, unsigned age)
{
    return (nav->next_heading + HEADING_HISTORY_SAMPLES - 1u - age) % HEADING_HISTORY_SAMPLES;
}

static void record_heading(BodyNavigation *nav, uint32_t time_ms)
{
    if (nav->heading_count != 0 && time_ms - nav->headings[heading_index(nav, 0)].time_ms > HEADING_MAX_GAP_MS) {
        nav->heading_count = 0;
    }
    nav->headings[nav->next_heading] = (HeadingSample){time_ms, nav->odometry.pose.heading_rad};
    nav->next_heading = (nav->next_heading + 1u) % HEADING_HISTORY_SAMPLES;
    if (nav->heading_count < HEADING_HISTORY_SAMPLES) {
        ++nav->heading_count;
    }
}

static uint32_t head_age_ms(const BodyNavigation *nav, uint32_t now_ms)
{
    const BodyMission *mission = &nav->wheels.drive.mission;
    return now_ms - mission->received_ms + mission->received.sample_age_ms + nav->config.head_timing.transport_ms;
}

static bool heading_at_age(const BodyNavigation *nav, uint32_t now_ms, uint32_t age_ms, float *heading)
{
    HeadingSample newer = nav->headings[heading_index(nav, 0)];
    for (unsigned i = 0; i < nav->heading_count; ++i) {
        const HeadingSample older = nav->headings[heading_index(nav, i)];
        const uint32_t older_age = now_ms - older.time_ms;
        if (older_age >= age_ms) {
            float sample_yaw_rad = older.yaw_rad;
            if (older_age != age_ms) {
                const float fraction = (float)(older_age - age_ms) / (float)(newer.time_ms - older.time_ms);
                sample_yaw_rad += fraction * remainderf(newer.yaw_rad - older.yaw_rad, TWO_PI_F);
            }
            *heading = sample_yaw_rad;
            return true;
        }
        newer = older;
    }
    return false;
}

static bool timed_head_transform(BodyNavigation *nav, uint32_t now_ms, float *transform)
{
    const BodyMission *mission = &nav->wheels.drive.mission;
    const HeadTiming *timing = &nav->config.head_timing;
    if (!body_mission_head_current(mission, now_ms) || nav->heading_count == 0) {
        return false;
    }
    const uint32_t age_ms = head_age_ms(nav, now_ms);
    const uint32_t uncertainty = timing->transport_uncertainty_ms;
    const uint32_t oldest = age_ms + uncertainty;
    const uint32_t newest = uncertainty < age_ms ? age_ms - uncertainty : 0u;
    const HeadingSample latest = nav->headings[heading_index(nav, 0)];
    float nominal_yaw, oldest_yaw, newest_yaw;
    if (oldest >= HEAD_MAX_SAMPLE_AGE_MS || latest.time_ms != now_ms ||
        !heading_at_age(nav, now_ms, age_ms, &nominal_yaw)) {
        return false;
    }
    if (uncertainty != 0u) {
        if (!heading_at_age(nav, now_ms, oldest, &oldest_yaw) ||
            !heading_at_age(nav, now_ms, newest, &newest_yaw)) {
            return false;
        }
        nav->head_timing_error_rad = fmaxf(fabsf(remainderf(oldest_yaw - nominal_yaw, TWO_PI_F)),
                                           fabsf(remainderf(newest_yaw - nominal_yaw, TWO_PI_F)));
        for (unsigned i = 0; i < nav->heading_count; ++i) {
            const HeadingSample sample = nav->headings[heading_index(nav, i)];
            const uint32_t sample_age = now_ms - sample.time_ms;
            if (sample_age > oldest) {
                break;
            }
            if (sample_age >= newest) {
                nav->head_timing_error_rad = fmaxf(nav->head_timing_error_rad,
                    fabsf(remainderf(sample.yaw_rad - nominal_yaw, TWO_PI_F)));
            }
        }
    }
    *transform = remainderf(timing->head_to_body_yaw_rad + nominal_yaw - latest.yaw_rad, TWO_PI_F);
    return nav->head_timing_error_rad <= HEAD_TIMING_YAW_LIMIT_RAD;
}

static float pose_speed_limit(const BodyNavigation *nav)
{
    const FieldPose *pose = &nav->odometry.pose;
    if (nav->config.stop_direction_deviation_rad > 0.0f) {
        return field_speed_limit_with_heading(&nav->config.field, pose->x_m, pose->y_m,
            nav->odometry.x_error_m, nav->odometry.y_error_m, pose->heading_rad,
            pose->heading_error_rad + nav->config.stop_direction_deviation_rad);
    }
    return field_speed_limit_with_error(&nav->config.field, pose->x_m, pose->y_m,
                                       nav->odometry.x_error_m, nav->odometry.y_error_m);
}

static float inward_weight(float distance_m)
{
    const float band_m = 0.50f;
    return fmaxf(0.0f, 1.0f - distance_m / band_m);
}

static float interior_steering_bias(const BodyNavigation *nav, const BodyInputs *inputs)
{
    const FieldLimit *field = &nav->config.field;
    const FieldPose *pose = &nav->odometry.pose;
    const BodyMission *mission = &nav->wheels.drive.mission;
    const float bearing = pose->heading_rad + inputs->head_sample_to_body_now_rad +
                          (float)mission->received.bearing_cdeg * CENTIDEG_TO_RAD;
    const float x = cosf(bearing), y = sinf(bearing);
    const float margin = field->footprint_m + field->position_margin_m;
    const float x_margin = nav->odometry.x_error_m + margin;
    const float y_margin = nav->odometry.y_error_m + margin;
    const float inward_x = inward_weight(pose->x_m - x_margin) -
                           inward_weight(field->width_m - pose->x_m - x_margin);
    const float inward_y = inward_weight(pose->y_m - y_margin) -
                           inward_weight(field->length_m - pose->y_m - y_margin);
    /* Steer away from traveling along the edge. Keep a perpendicular approach to the lamp. */
#ifdef BODY_INTERIOR_ARC_FACTOR
    const float factor = BODY_INTERIOR_ARC_FACTOR;
#else
    const float factor = 0.40f;
#endif
    const float adjusted_x = x + factor * inward_x * fabsf(y) * fmaxf(0.0f, 1.0f - inward_x * x);
    const float adjusted_y = y + factor * inward_y * fabsf(x) * fmaxf(0.0f, 1.0f - inward_y * y);
    return remainderf(atan2f(adjusted_y, adjusted_x) - bearing, TWO_PI_F);
}

static void clear_bearing_range(BodyNavigation *nav)
{
    nav->bearing_tracker.count = 0;
    nav->range_has_sequence = false;
    nav->last_bearing_range.valid = false;
}

static void update_bearing_range(BodyNavigation *nav, BodyInputs *inputs, uint32_t now_ms)
{
    const BearingRangeConfig *config = &nav->config.bearing_range;
    const BodyMission *mission = &nav->wheels.drive.mission;
    const FieldPose *pose = &nav->odometry.pose;
    if (nav->range_lock_epoch != mission->head_lock_epoch) {
        /* The receiver may have lost and regained lock between navigation ticks. */
        clear_bearing_range(nav);
        nav->range_lock_epoch = mission->head_lock_epoch;
    }
    if (!inputs->reference_valid || !body_mission_head_current(mission, now_ms) ||
        mission->lock_frames < HEAD_LOCK_FRAMES || mission->received.range_mm != 0) {
        clear_bearing_range(nav);
        return;
    }
    const float speed_bound = inputs->range_closing_speed_bound_mps;
    if (!nav->range_has_sequence || mission->received.sequence != nav->range_sequence) {
        const float position_error = pose->position_error_m + config->optical_offset_m +
                                     speed_bound * (float)(head_age_ms(nav, now_ms) +
                                         nav->config.head_timing.transport_uncertainty_ms) * 0.001f;
        const BearingRay ray = {
            .x_m = pose->x_m, .y_m = pose->y_m, .time_ms = now_ms,
            .angle_rad = pose->heading_rad + inputs->head_sample_to_body_now_rad +
                         (float)mission->received.bearing_cdeg * CENTIDEG_TO_RAD,
            .position_error_m = position_error,
            .angle_error_rad = pose->heading_error_rad + config->optical_error_rad + nav->head_timing_error_rad,
        };
        nav->last_bearing_range = bearing_range_observe(&nav->bearing_tracker, config, &ray,
            nav->config.field.width_m, nav->config.field.length_m);
        nav->range_sequence = mission->received.sequence;
        nav->range_update_ms = now_ms;
        nav->range_has_sequence = true;
    }
    if (nav->last_bearing_range.valid && now_ms - nav->range_update_ms <= config->window_ms) {
        const float moved = speed_bound * (float)(now_ms - nav->range_update_ms) * 0.001f;
        BeaconRangeBounds bounds = nav->last_bearing_range;
        bounds.lower_m = fmaxf(0.0f, bounds.lower_m - moved);
        bounds.upper_m += moved;
        if (bounds.upper_m - bounds.lower_m <= config->max_span_m) {
            nav->estimated_range = bounds;
            inputs->local_range_valid = config->use_for_speed;
            inputs->local_range_lower_m = bounds.lower_m;
        }
    }
}

bool navigation_init(BodyNavigation *nav, const NavigationConfig *config,
                     const FieldPose *anchor, const WheelDriveConfig *wheels,
                     const WheelBoard *board, const WheelEncoders *encoders,
                     const TimedImu *imu, uint32_t session, uint32_t now_ms)
{
    *nav = (BodyNavigation){.config = *config};
    const bool drive_ready = wheel_drive_init(&nav->wheels, wheels, board, encoders, session, now_ms);
    BodyApproachLimits approach = config->approach;
    if (approach.no_range_mps == 0.0f && approach.crossing_mps == 0.0f && approach.range_error_m == 0.0f) {
        approach.no_range_mps = BODY_UNRANGED_SPEED_MPS;
        approach.crossing_mps = BODY_CROSSING_SPEED_MPS;
    }
    approach.brake_mps2 = config->field.brake_mps2;
    approach.stop_latency_s = config->field.stop_latency_s;
    if (!drive_ready || !isfinite(config->speed_error_mps) || config->speed_error_mps < 0.0f ||
        !isfinite(config->stop_direction_deviation_rad) || config->stop_direction_deviation_rad < 0.0f ||
        !isfinite(config->field.position_margin_m) || config->field.position_margin_m < 0.0f ||
        !body_mission_set_approach(&nav->wheels.drive.mission, &approach) ||
        !body_mission_set_head_transport(&nav->wheels.drive.mission,
            (uint32_t)config->head_timing.transport_ms + config->head_timing.transport_uncertainty_ms) ||
        !bearing_range_config_valid(&config->bearing_range) ||
        (config->bearing_range.enabled && !config->head_timing.use_history) ||
        (config->head_timing.use_history && !isfinite(config->head_timing.head_to_body_yaw_rad)) ||
        !odometry_init(&nav->odometry, &config->odometry, anchor, imu, encoders->time_ms, now_ms)) {
        return false;
    }
    if (pose_speed_limit(nav) <= config->speed_error_mps) {
        nav->odometry.status = ODOM_UNANCHORED;
        return false;
    }
    if (config->head_timing.use_history) {
        record_heading(nav, encoders->time_ms);
    }
    return true;
}

BodyCommand navigation_tick(BodyNavigation *nav, const BodyInputs *raw_inputs,
                            const WheelEncoders *encoders, const TimedImu *imu, uint32_t now_ms)
{
    BodyInputs inputs = *raw_inputs;
    inputs.preserve_lock_on_speed_hold = false;
    inputs.local_range_valid = false;
    inputs.steering_bias_rad = 0.0f;
    /* Apply the same motion bound to measurement age and cached ranges.
     * The sphere can still exceed the field speed during braking or a hold. */
    inputs.range_closing_speed_bound_mps = fmaxf(nav->config.field.max_speed_mps,
        nav->wheels.config.max_feedback_mps / nav->wheels.config.forward_scale) + nav->config.speed_error_mps;
    nav->estimated_range.valid = false;
    bool updated_reference = false;
    nav->safe_speed_mps = 0.0f;
    nav->field_overspeed = false;
    nav->head_reference_valid = false;
    nav->head_to_body_now_rad = 0.0f;
    nav->head_timing_error_rad = 0.0f;
    nav->steering_bias_rad = 0.0f;
    if (!inputs.stop_requested) {
        WheelTravel travel;
        if (wheel_drive_observe(&nav->wheels, encoders, now_ms, &travel) &&
            odometry_update(&nav->odometry, &nav->wheels.config, &travel, imu, now_ms)) {
            if (nav->config.head_timing.use_history) {
                record_heading(nav, travel.time_ms);
                inputs.reference_valid = inputs.reference_valid &&
                    timed_head_transform(nav, now_ms, &inputs.head_sample_to_body_now_rad);
            }
            const BodyMission *mission = &nav->wheels.drive.mission;
            if (body_mission_head_current(mission, now_ms)) {
                const uint32_t age_bound_ms = head_age_ms(nav, now_ms) + nav->config.head_timing.transport_uncertainty_ms;
                if (mission->received.range_mm != 0) {
                    inputs.range_motion_margin_m += inputs.range_closing_speed_bound_mps *
                                                    (float)age_bound_ms * 0.001f;
                }
            } else if (mission->has_sequence) {
                inputs.reference_valid = false;
            }
            nav->head_reference_valid = inputs.reference_valid;
            if (inputs.reference_valid) {
                nav->head_to_body_now_rad = inputs.head_sample_to_body_now_rad;
            }
            if (nav->config.bearing_range.enabled) {
                update_bearing_range(nav, &inputs, now_ms);
                updated_reference = true;
            }
            const float permitted = pose_speed_limit(nav);
            const float scale = 2.0f * nav->wheels.config.forward_scale;
            const float interval_s = (float)travel.elapsed_ms * 0.001f;
            /* The PI feedback filter delays rising speed. Also check this
             * interval's unfiltered translation before granting drive. */
            const float measured = fabsf(travel.travel_m[WHEEL_LEFT] + travel.travel_m[WHEEL_RIGHT]) /
                                   (scale * interval_s);
            const float filtered = fabsf(nav->wheels.wheel[WHEEL_LEFT].speed_mps +
                                         nav->wheels.wheel[WHEEL_RIGHT].speed_mps) / scale;
            const float speed = fmaxf(measured, filtered);
            const float margin = nav->config.speed_error_mps;
            nav->field_overspeed = permitted > margin && speed + margin >= permitted;
            if (speed + margin < permitted) {
                nav->safe_speed_mps = permitted - margin;
            }
        }
    }
    if (nav->config.bearing_range.enabled && !updated_reference) {
        clear_bearing_range(nav);
    }
    inputs.speed_ceiling_mps = isfinite(raw_inputs->speed_ceiling_mps)
        ? fminf(raw_inputs->speed_ceiling_mps, nav->safe_speed_mps) : 0.0f;
    inputs.preserve_lock_on_speed_hold = nav->config.preserve_lock_on_overspeed && nav->field_overspeed &&
        isfinite(raw_inputs->speed_ceiling_mps) && raw_inputs->speed_ceiling_mps > 0.0f;
    if (nav->config.interior_arc && inputs.speed_ceiling_mps > 0.0f && inputs.reference_valid &&
        body_mission_head_current(&nav->wheels.drive.mission, now_ms)) {
        inputs.steering_bias_rad = interior_steering_bias(nav, &inputs);
    }
    const BodyCommand command = wheel_drive_commit(&nav->wheels, &inputs, now_ms);
    if (command.drive_enabled) {
        nav->steering_bias_rad = inputs.steering_bias_rad;
    }
    return command;
}
