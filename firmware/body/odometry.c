#include "odometry.h"

#include "params.h"

#include <math.h>

#define PI_F 3.14159265358979323846f
#define GRAVITY_MPS2 9.80665f

static bool nonnegative(float number)
{
    return isfinite(number) && number >= 0.0f;
}

static float norm(const float v[3])
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

/* Maximum absolute cosine anywhere in [center - radius, center + radius].
 * Absolute cosine peaks at integer multiples of pi. */
static float peak_abs_cos(float center, float radius)
{
    const float angle_to_peak = fabsf(remainderf(center, PI_F));
    return cosf(fmaxf(0.0f, angle_to_peak - radius));
}

static uint32_t time_separation(uint32_t a, uint32_t b)
{
    const uint32_t forward = a - b;
    const uint32_t backward = b - a;
    return forward < backward ? forward : backward;
}

static bool fresh_imu(const TimedImu *imu, uint32_t wheel_ms, uint32_t now_ms)
{
    if (imu->imu.saturated || now_ms - imu->time_ms > ODOM_IMU_MAX_AGE_MS ||
        time_separation(imu->time_ms, wheel_ms) > ODOM_SENSOR_SKEW_MS) {
        return false;
    }
    for (unsigned i = 0; i < 3; ++i) {
        if (!isfinite(imu->imu.accel_mps2[i]) || !isfinite(imu->imu.gyro_rad_s[i])) {
            return false;
        }
    }
    return true;
}

static bool gravity_from_accel(const TimedImu *imu, float up[3])
{
    const float magnitude = norm(imu->imu.accel_mps2);
    if (!(fabsf(magnitude - GRAVITY_MPS2) <= ODOM_ACCEL_GRAVITY_TOL_MPS2)) {
        return false;
    }
    for (unsigned i = 0; i < 3; ++i) {
        up[i] = imu->imu.accel_mps2[i] / magnitude;
    }
    return true;
}

static bool valid_limits(const OdometryLimits *l)
{
    return isfinite(l->gyro_bias_rad_s[0]) && isfinite(l->gyro_bias_rad_s[1]) &&
        isfinite(l->gyro_bias_rad_s[2]) &&
        nonnegative(l->gyro_rate_error_rad_s) && nonnegative(l->gyro_scale_error) &&
        nonnegative(l->distance_error_per_m) && nonnegative(l->lateral_error_per_m) && nonnegative(l->residual_drift_mps) &&
        nonnegative(l->constant_wheel_scale_error) && l->constant_wheel_scale_error < 1.0f &&
        (l->constant_wheel_scale_error == 0.0f || l->constant_gyro_scale) &&
        (!l->bound_gyro_rate_by_displacement || l->constant_gyro_scale) &&
        nonnegative(l->slip_drift_mps) && nonnegative(l->slip_disagreement_rad_s) &&
        nonnegative(l->max_position_error_m) && l->max_position_error_m > 0.0f &&
        l->max_heading_error_rad > 0.0f && l->max_heading_error_rad < PI_F;
}

static float heading_rate(const float up[3], const float angular_rate[3])
{
    /* Heading is the azimuth of body +X projected onto the field plane. */
    return (up[1] * angular_rate[1] + up[2] * angular_rate[2]) / (1.0f - up[0] * up[0]);
}

bool odometry_init(FieldOdometry *odom, const OdometryLimits *limits, const FieldPose *anchor,
                   const TimedImu *imu, uint32_t wheel_ms, uint32_t now_ms)
{
    *odom = (FieldOdometry){.pose = *anchor, .limits = *limits, .last_wheel_ms = wheel_ms,
                           .last_imu_ms = imu->time_ms, .last_gravity_ms = imu->time_ms};
    if (!valid_limits(limits) || !isfinite(anchor->x_m) || !isfinite(anchor->y_m) ||
        !isfinite(anchor->heading_rad) || !nonnegative(anchor->position_error_m) ||
        !nonnegative(anchor->heading_error_rad) || anchor->position_error_m >= limits->max_position_error_m ||
        anchor->heading_error_rad >= limits->max_heading_error_rad) {
        return false;
    }
    float rate[3];
    for (unsigned i = 0; i < 3; ++i) {
        rate[i] = imu->imu.gyro_rad_s[i] - limits->gyro_bias_rad_s[i];
    }
    if (!fresh_imu(imu, wheel_ms, now_ms) || !gravity_from_accel(imu, odom->up) ||
        odom->up[2] < ODOM_MIN_UP_Z || !(norm(rate) <= ODOM_STATIONARY_RAD_S)) {
        odom->status = ODOM_SENSOR_FAULT;
        return false;
    }
    odom->pose.heading_rad = remainderf(anchor->heading_rad, 2.0f * PI_F);
    odom->x_error_m = anchor->position_error_m;
    odom->y_error_m = anchor->position_error_m;
    odom->start_heading_error_rad = anchor->heading_error_rad;
    odom->start_x_m = anchor->x_m;
    odom->start_y_m = anchor->y_m;
    odom->independent_radial_error_m = anchor->position_error_m;
    odom->independent_x_error_m = anchor->position_error_m;
    odom->independent_y_error_m = anchor->position_error_m;
    odom->integral_radial_error_m = anchor->position_error_m;
    odom->integral_x_error_m = anchor->position_error_m;
    odom->integral_y_error_m = anchor->position_error_m;
    odom->yaw_rate_rad_s = heading_rate(odom->up, rate);
    odom->status = ODOM_VALID;
    return true;
}

static bool update_vertical(FieldOdometry *odom, const TimedImu *imu, const float rate[3], float dt)
{
    const float *u = odom->up;
    float next[3] = {
        u[0] + (u[1] * rate[2] - u[2] * rate[1]) * dt,
        u[1] + (u[2] * rate[0] - u[0] * rate[2]) * dt,
        u[2] + (u[0] * rate[1] - u[1] * rate[0]) * dt,
    };
    float accel_up[3];
    if (gravity_from_accel(imu, accel_up) &&
        next[0] * accel_up[0] + next[1] * accel_up[1] + next[2] * accel_up[2] >= ODOM_ACCEL_ALIGNMENT_MIN) {
        const float weight = dt / (ODOM_GRAVITY_FILTER_S + dt);
        for (unsigned i = 0; i < 3; ++i) {
            next[i] += weight * (accel_up[i] - next[i]);
        }
        odom->last_gravity_ms = imu->time_ms;
    }
    const float length = norm(next);
    if (!isfinite(length) || length <= 0.0f || next[2] / length < ODOM_MIN_UP_Z ||
        imu->time_ms - odom->last_gravity_ms > ODOM_GRAVITY_MAX_GAP_MS) {
        return false;
    }
    for (unsigned i = 0; i < 3; ++i) {
        odom->up[i] = next[i] / length;
    }
    return true;
}

static double integral_moment(double *position, double *mean, double *variance,
                              double delta, double time, double dt)
{
    /* Merge the uniform-in-time linear segment with all previous segments. */
    const double offset = *position + 0.5 * delta - *mean;
    *variance += dt * (delta * delta / 12.0 + offset * offset * (1.0 - dt / time));
    *mean += offset * (dt / time);
    *position += delta;
    const double centered = *position - *mean;
    return *variance + time * centered * centered;
}

static void bound_rate_error(FieldOdometry *odom, float dt, float dx, float dy, float distance,
                             float turn, float fixed_heading_error, float heading_factor,
                             const float translation[3], const float fixed[3], float scale_remainder)
{
    OdometryRateIntegral *integral = &odom->rate_integral;
    const double time = integral->time_s + dt;
    integral->time_s = time;
    const double x_moment = integral_moment(&integral->x_m, &integral->mean_x_m,
                                          &integral->variance_x_m2_s, dx, time, dt);
    const double y_moment = integral_moment(&integral->y_m, &integral->mean_y_m,
                                          &integral->variance_y_m2_s, dy, time, dt);
    /* The straight chord proxy shares the arc endpoints. At intermediate
     * times, the difference of its velocity from the arc is bounded by the
     * largest direction chord across the interval (at most |turn|). */
    integral->segment_error_m_s += dt * fabs((double)distance) * (fabs((double)turn) + 1e-5);
    const double rate_error = odom->limits.gyro_rate_error_rad_s;
    const double angle = rate_error * time;
    integral->rotation_remainder_m += fabs((double)distance) * angle * (fixed_heading_error + 0.5 * angle);

    /* Switching the order of integration makes each elementary rate error
     * rotate only the displacement AFTER it occurred. Cauchy-Schwarz bounds
     * the integral of those remaining distances by sqrt(time * moment). */
    const double remainder = rate_error * integral->segment_error_m_s + integral->rotation_remainder_m;
    const double common = (double)heading_factor * scale_remainder;
    odom->integral_radial_error_m = nextafterf((float)(odom->integral_radial_error_m + (double)translation[0] + common), INFINITY);
    odom->integral_x_error_m = nextafterf((float)(odom->integral_x_error_m + (double)translation[1] + common), INFINITY);
    odom->integral_y_error_m = nextafterf((float)(odom->integral_y_error_m + (double)translation[2] + common), INFINITY);
    const double radial = heading_factor * (rate_error * sqrt(time * (x_moment + y_moment)) + remainder);
    const double x = heading_factor * (rate_error * sqrt(time * y_moment) + remainder);
    const double y = heading_factor * (rate_error * sqrt(time * x_moment) + remainder);

    /* Combine these bounds only for this output. The conventional stepwise
     * sums remain independent and are still used on the next update. */
    const float total_radial = nextafterf((float)(odom->integral_radial_error_m + radial + fixed[0]), INFINITY);
    const float total_x = nextafterf((float)(odom->integral_x_error_m + x + fixed[1]), INFINITY);
    const float total_y = nextafterf((float)(odom->integral_y_error_m + y + fixed[2]), INFINITY);
    odom->pose.position_error_m = fminf(odom->pose.position_error_m, total_radial);
    odom->x_error_m = fminf(odom->pose.position_error_m, fminf(odom->x_error_m, total_x));
    odom->y_error_m = fminf(odom->pose.position_error_m, fminf(odom->y_error_m, total_y));
}

bool odometry_update(FieldOdometry *odom, const WheelDriveConfig *drive, const WheelTravel *travel,
                     const TimedImu *imu, uint32_t now_ms)
{
    if (odom->status != ODOM_VALID) {
        return false;
    }
    const uint32_t imu_ms = imu->time_ms - odom->last_imu_ms;
    const uint32_t wheel_ms = travel->time_ms - odom->last_wheel_ms;
    if (!fresh_imu(imu, travel->time_ms, now_ms) || imu_ms > CONTROL_MAX_INTERVAL_MS ||
        wheel_ms == 0 || wheel_ms > CONTROL_MAX_INTERVAL_MS || wheel_ms != travel->elapsed_ms) {
        odom->status = ODOM_SENSOR_FAULT;
        return false;
    }
    const float dt = (float)wheel_ms * 0.001f;
    /* IMU sampling and wheel snapshots run on different clocks. Hold a still
     * fresh rate for the wheel interval, and process each gravity sample once. */
    float yaw_rate = odom->yaw_rate_rad_s;
    if (imu_ms != 0) {
        float rate[3];
        for (unsigned i = 0; i < 3; ++i) {
            rate[i] = imu->imu.gyro_rad_s[i] - odom->limits.gyro_bias_rad_s[i];
        }
        if (!update_vertical(odom, imu, rate, (float)imu_ms * 0.001f)) {
            odom->status = ODOM_SENSOR_FAULT;
            return false;
        }
        yaw_rate = heading_rate(odom->up, rate);
    }
    const float average_rate = 0.5f * (yaw_rate + odom->yaw_rate_rad_s);
    const float turn = average_rate * dt;
    const float left = travel->travel_m[WHEEL_LEFT];
    const float right = travel->travel_m[WHEEL_RIGHT];
    const float distance = (left + right) / (2.0f * drive->forward_scale);
    const float wheel_distance = (fabsf(left) + fabsf(right)) / (2.0f * drive->forward_scale);
    const float wheel_yaw = (right - left) / (2.0f * drive->yaw_arm_m);
    const float disagreement = fabsf(wheel_yaw / dt - average_rate);
    const float weight = dt / (ODOM_DISAGREEMENT_FILTER_S + dt);
    odom->yaw_disagreement_rad_s += weight * (disagreement - odom->yaw_disagreement_rad_s);

    FieldPose *pose = &odom->pose;
    const OdometryLimits *l = &odom->limits;
    const float half_turn = 0.5f * turn;
    const float arc = fabsf(half_turn) > 0.0001f ? sinf(half_turn) / half_turn : 1.0f;
    const float midpoint = pose->heading_rad + half_turn;
    const float cosine = cosf(midpoint);
    const float sine = sinf(midpoint);
    const float step_x = distance * arc * cosine;
    const float step_y = distance * arc * sine;
    pose->x_m += step_x;
    pose->y_m += step_y;
    pose->heading_rad = remainderf(pose->heading_rad + turn, 2.0f * PI_F);
    const float previous_heading_error = pose->heading_error_rad;
    if (l->constant_gyro_scale) {
        odom->signed_gyro_turn_rad += turn;
        odom->gyro_rate_error_rad += l->gyro_rate_error_rad_s * dt;
        pose->heading_error_rad = odom->start_heading_error_rad + odom->gyro_rate_error_rad +
            l->gyro_scale_error * fabsf(odom->signed_gyro_turn_rad);
    } else {
        pose->heading_error_rad += l->gyro_rate_error_rad_s * dt + l->gyro_scale_error * fabsf(turn);
    }
    /* The largest endpoint also bounds the error within a constant-rate
     * interval, including a reverse turn that reduces the scale term. */
    const float interval_heading_error = fmaxf(previous_heading_error, pose->heading_error_rad);
    /* Heading error displaces the end of each step by at most the arc chord. */
    const float uncorrelated_heading_error = l->constant_gyro_scale ? odom->gyro_rate_error_rad : interval_heading_error;
    const float chord = 2.0f * sinf(fminf(PI_F, uncorrelated_heading_error) * 0.5f);
    const float wheel_error = wheel_distance * l->distance_error_per_m;
    float drift_error = l->residual_drift_mps * dt;
    if (odom->yaw_disagreement_rad_s > l->slip_disagreement_rad_s) {
        drift_error += l->slip_drift_mps * dt;
    }
    const float translation_error = wheel_error + drift_error;
    /* The difference of unit headings is a chord perpendicular to their
     * midpoint heading. Over the wheel interval the nominal heading spans
     * the turn, while that chord midpoint adds at most half the heading error. */
    const float turn_span = fabsf(half_turn);
    const float scale_heading_error = l->constant_gyro_scale ?
        l->gyro_scale_error * fmaxf(fabsf(odom->signed_gyro_turn_rad - turn), fabsf(odom->signed_gyro_turn_rad)) : 0.0f;
    const float start_heading_error = l->constant_gyro_scale ? odom->start_heading_error_rad : 0.0f;
    const float chord_span = turn_span + start_heading_error + scale_heading_error + 0.5f * uncorrelated_heading_error;
    const float x_chord = chord * peak_abs_cos(midpoint - 0.5f * PI_F, chord_span);
    const float y_chord = chord * peak_abs_cos(midpoint, chord_span);
    float x_translation = translation_error;
    float y_translation = translation_error;
    if (l->lateral_error_per_m > 0.0f) {
        /* The radial envelope still applies. Independently project the
         * along-track and lateral components over the whole heading arc. */
        const float angle_span = turn_span + interval_heading_error;
        const float x_projection = peak_abs_cos(midpoint, angle_span);
        const float y_projection = peak_abs_cos(midpoint - 0.5f * PI_F, angle_span);
        const float lateral_error = wheel_distance * l->lateral_error_per_m;
        x_translation = drift_error + fminf(wheel_error, x_projection * wheel_error + y_projection * lateral_error);
        y_translation = drift_error + fminf(wheel_error, y_projection * wheel_error + x_projection * lateral_error);
    }
    if (l->constant_gyro_scale) {
        const float wheel_scale = l->constant_wheel_scale_error;
        const float heading_factor = 1.0f + wheel_scale;
        /* First-order derivative of the path with respect to a single scale
         * coefficient. Earlier and later contributions use the same sign. */
        const float midpoint_turn = odom->signed_gyro_turn_rad - half_turn;
        const float step_sensitivity = distance * midpoint_turn;
        odom->scale_sensitivity_x_m -= step_sensitivity * sine;
        odom->scale_sensitivity_y_m += step_sensitivity * cosine;
        /* Enclose both the change of the derivative within this arc and the
         * second-order remainder of rotating a unit heading vector. */
        const float scale_remainder = fabsf(distance) * (l->gyro_scale_error * turn_span * (1.0f + fabsf(midpoint_turn)) +
                                                         0.5f * scale_heading_error * scale_heading_error);
        odom->independent_radial_error_m += translation_error + heading_factor * (fabsf(distance) * chord + scale_remainder);
        odom->independent_x_error_m += x_translation + heading_factor * (fabsf(distance) * x_chord + scale_remainder);
        odom->independent_y_error_m += y_translation + heading_factor * (fabsf(distance) * y_chord + scale_remainder);

        /* The initial heading error rotates the whole path about its start.
         * Apply it once to the net displacement, including the scale term. */
        const float dx = pose->x_m - odom->start_x_m;
        const float dy = pose->y_m - odom->start_y_m;
        const float displacement = hypotf(dx, dy);
        const float scale_radius = l->gyro_scale_error * hypotf(odom->scale_sensitivity_x_m, odom->scale_sensitivity_y_m);
        const float start_chord = 2.0f * sinf(0.5f * start_heading_error);
        const float start_radius = start_chord * displacement;
        const float start_remainder = 0.5f * start_heading_error * start_heading_error * displacement;
        const float axis_remainder = start_remainder + start_chord * scale_radius;
        const float fixed_wheel[3] = {wheel_scale * displacement, wheel_scale * fabsf(dx), wheel_scale * fabsf(dy)};
        const float fixed_rotation[3] = {
            heading_factor * (scale_radius + start_radius),
            heading_factor * (start_heading_error * fabsf(dy) +
                              l->gyro_scale_error * fabsf(odom->scale_sensitivity_x_m) + axis_remainder),
            heading_factor * (start_heading_error * fabsf(dx) +
                              l->gyro_scale_error * fabsf(odom->scale_sensitivity_y_m) + axis_remainder),
        };
        pose->position_error_m = odom->independent_radial_error_m + fixed_wheel[0] + fixed_rotation[0];
        odom->x_error_m = fminf(pose->position_error_m, odom->independent_x_error_m + fixed_wheel[1] + fixed_rotation[1]);
        odom->y_error_m = fminf(pose->position_error_m, odom->independent_y_error_m + fixed_wheel[2] + fixed_rotation[2]);
        if (l->bound_gyro_rate_by_displacement) {
            const float translation[3] = {translation_error, x_translation, y_translation};
            const float fixed[3] = {fixed_wheel[0] + fixed_rotation[0], fixed_wheel[1] + fixed_rotation[1],
                                    fixed_wheel[2] + fixed_rotation[2]};
            bound_rate_error(odom, dt, step_x, step_y, distance, turn, start_heading_error + scale_heading_error,
                             heading_factor, translation, fixed, scale_remainder);
        }
    } else {
        pose->position_error_m += translation_error + fabsf(distance) * chord;
        odom->x_error_m = fminf(pose->position_error_m,
                               odom->x_error_m + x_translation + fabsf(distance) * x_chord);
        odom->y_error_m = fminf(pose->position_error_m,
                               odom->y_error_m + y_translation + fabsf(distance) * y_chord);
    }
    odom->last_wheel_ms = travel->time_ms;
    odom->last_imu_ms = imu->time_ms;
    odom->yaw_rate_rad_s = yaw_rate;
    if (!isfinite(pose->x_m) || !isfinite(pose->y_m) || !isfinite(pose->heading_rad) ||
        !(pose->position_error_m < l->max_position_error_m) ||
        !(pose->heading_error_rad < l->max_heading_error_rad)) {
        odom->status = ODOM_ERROR_LIMIT;
    }
    return odom->status == ODOM_VALID;
}
