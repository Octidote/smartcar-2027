#include "field_limit.h"

#include <math.h>

#define PI_F 3.14159265358979323846f

/* Distance from the cone centre to the nearest peak of |cos|. */
static float peak_projection(float distance_to_axis, float deviation)
{
    /* Widen the cone for float angle reduction and subtraction in [-pi, pi]. */
    const float angle = fmaxf(0.0f, distance_to_axis - deviation - 0.000001f);
    return nextafterf(cosf(angle), 1.0f);
}

static float speed_limit(const FieldLimit *limit, float x_m, float y_m,
                         float x_error_m, float y_error_m, float x_fraction, float y_fraction)
{
    if (!isfinite(x_m) || !isfinite(y_m) || !isfinite(limit->width_m) ||
        !isfinite(limit->length_m) || !isfinite(limit->footprint_m) ||
        !isfinite(limit->position_margin_m) || !isfinite(limit->stop_latency_s) ||
        !isfinite(limit->brake_mps2) || !isfinite(limit->max_speed_mps) ||
        !isfinite(x_error_m) || x_error_m < 0.0f || !isfinite(y_error_m) || y_error_m < 0.0f ||
        limit->footprint_m <= 0.0f || limit->position_margin_m < 0.0f ||
        limit->stop_latency_s < 0.0f || limit->brake_mps2 <= 0.0f ||
        limit->max_speed_mps <= 0.0f) {
        return 0.0f;
    }

    const float margin = limit->footprint_m + limit->position_margin_m;
    const float side_clearance = fminf(x_m, limit->width_m - x_m) - x_error_m - margin;
    const float end_clearance = fminf(y_m, limit->length_m - y_m) - y_error_m - margin;
    if (side_clearance <= 0.0f || end_clearance <= 0.0f) {
        return 0.0f;
    }

    /* Each axis gets its own bound on the projection of the stopping path. */
    const float side_distance = x_fraction > 0.0f ? side_clearance / x_fraction : INFINITY;
    const float end_distance = y_fraction > 0.0f ? end_clearance / y_fraction : INFINITY;
    const float clearance = fminf(side_distance, end_distance);
    const float delay_term = limit->brake_mps2 * limit->stop_latency_s;
    const float distance_term = 2.0f * limit->brake_mps2 * clearance;
    const float max_safe_speed = distance_term /
                               (sqrtf(delay_term * delay_term + distance_term) + delay_term);
    if (!isfinite(max_safe_speed)) {
        return 0.0f;
    }
    return fminf(max_safe_speed, limit->max_speed_mps);
}

float field_speed_limit_with_error(const FieldLimit *limit, float x_m, float y_m,
                                   float x_error_m, float y_error_m)
{
    return speed_limit(limit, x_m, y_m, x_error_m, y_error_m, 1.0f, 1.0f);
}

float field_speed_limit_with_heading(const FieldLimit *limit, float x_m, float y_m,
                                     float x_error_m, float y_error_m, float heading_rad,
                                     float deviation_rad)
{
    if (!isfinite(heading_rad) || !isfinite(deviation_rad) || deviation_rad < 0.0f) {
        return 0.0f;
    }
    if (deviation_rad >= 1.570796f || fabsf(heading_rad) > PI_F) {
        return field_speed_limit_with_error(limit, x_m, y_m, x_error_m, y_error_m);
    }
    /* The cone covers both signs at every instant during braking. The two
     * axes' angular distances from the cone centre add to pi/2. */
    const float x_axis = fabsf(remainderf(heading_rad, PI_F));
    const float x_fraction = peak_projection(x_axis, deviation_rad);
    const float y_fraction = peak_projection(0.5f * PI_F - x_axis, deviation_rad);
    return speed_limit(limit, x_m, y_m, x_error_m, y_error_m, x_fraction, y_fraction);
}

float field_speed_limit(const FieldLimit *limit, float x_m, float y_m)
{
    return field_speed_limit_with_error(limit, x_m, y_m, 0.0f, 0.0f);
}
