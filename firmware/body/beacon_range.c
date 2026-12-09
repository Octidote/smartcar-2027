#include "beacon_range.h"

#include <math.h>
#include <string.h>

#define PI_F 3.14159265358979323846f
enum { MAX_VERTICES = 4 + 2 * (BEARING_RANGE_RAYS + 1) };

typedef struct {
    float x;
    float y;
} Point;

typedef struct {
    Point points[MAX_VERTICES];
    unsigned count;
} Polygon;

static bool nonnegative(float value)
{
    return isfinite(value) && value >= 0.0f;
}

bool bearing_range_config_valid(const BearingRangeConfig *c)
{
    return !c->enabled || (
        isfinite(c->optical_error_rad) && c->optical_error_rad > 0.0f && c->optical_error_rad < PI_F / 2.0f &&
        nonnegative(c->optical_offset_m) && isfinite(c->min_baseline_m) && c->min_baseline_m > 0.0f &&
        isfinite(c->parallax_margin_rad) && c->parallax_margin_rad > 0.0f && c->parallax_margin_rad < PI_F / 2.0f &&
        isfinite(c->max_span_m) && c->max_span_m > 0.0f && c->window_ms > 0u && c->window_ms <= INT32_MAX);
}

static float signed_distance(Point p, const BearingRay *ray, Point normal)
{
    return (p.x - ray->x_m) * normal.x + (p.y - ray->y_m) * normal.y + ray->position_error_m;
}

static void clip(Polygon *polygon, const BearingRay *ray, Point normal)
{
    Polygon next = {.count = 0};
    for (unsigned i = 0; i < polygon->count; ++i) {
        const Point a = polygon->points[i];
        const Point b = polygon->points[(i + 1u) % polygon->count];
        const float da = signed_distance(a, ray, normal);
        const float db = signed_distance(b, ray, normal);
        if (da >= 0.0f) {
            if (next.count == MAX_VERTICES) {
                polygon->count = 0;
                return;
            }
            next.points[next.count++] = a;
        }
        if ((da < 0.0f && db > 0.0f) || (da > 0.0f && db < 0.0f)) {
            if (next.count == MAX_VERTICES) {
                polygon->count = 0;
                return;
            }
            const float u = da / (da - db);
            next.points[next.count++] = (Point){a.x + u * (b.x - a.x), a.y + u * (b.y - a.y)};
        }
    }
    *polygon = next;
}

static void intersect_ray(Polygon *polygon, const BearingRay *ray)
{
    const float low = ray->angle_rad - ray->angle_error_rad;
    const float high = ray->angle_rad + ray->angle_error_rad;
    /* Shift each side of the angular wedge outwards by the origin error. */
    clip(polygon, ray, (Point){-sinf(low), cosf(low)});
    clip(polygon, ray, (Point){sinf(high), -cosf(high)});
}

static BeaconRangeBounds interval(const Polygon *polygon, const BearingRay *origin)
{
    /* The rectangle enclosing the intersection gives a conservative distance interval. */
    float min_x = INFINITY, min_y = INFINITY, max_x = -INFINITY, max_y = -INFINITY;
    for (unsigned i = 0; i < polygon->count; ++i) {
        const Point p = polygon->points[i];
        min_x = fminf(min_x, p.x);
        min_y = fminf(min_y, p.y);
        max_x = fmaxf(max_x, p.x);
        max_y = fmaxf(max_y, p.y);
    }
    const float dx_min = fmaxf(0.0f, fmaxf(min_x - origin->x_m, origin->x_m - max_x));
    const float dy_min = fmaxf(0.0f, fmaxf(min_y - origin->y_m, origin->y_m - max_y));
    const float dx_max = fmaxf(fabsf(min_x - origin->x_m), fabsf(max_x - origin->x_m));
    const float dy_max = fmaxf(fabsf(min_y - origin->y_m), fabsf(max_y - origin->y_m));
    return (BeaconRangeBounds){.valid = true,
        .lower_m = fmaxf(0.0f, hypotf(dx_min, dy_min) - origin->position_error_m),
        .upper_m = hypotf(dx_max, dy_max) + origin->position_error_m};
}

static void drop_oldest(BearingRange *tracker)
{
    --tracker->count;
    memmove(tracker->rays, tracker->rays + 1, tracker->count * sizeof(tracker->rays[0]));
}

static bool distinct_origin(const BearingRange *tracker, const BearingRay *ray, float baseline)
{
    for (unsigned i = 0; i < tracker->count; ++i) {
        const BearingRay *old = &tracker->rays[i];
        if (hypotf(old->x_m - ray->x_m, old->y_m - ray->y_m) <
            baseline + old->position_error_m + ray->position_error_m) {
            return false;
        }
    }
    return true;
}

static bool enough_parallax(const BearingRange *tracker, float margin)
{
    for (unsigned i = 0; i < tracker->count; ++i) {
        const BearingRay *a = &tracker->rays[i];
        for (unsigned j = i + 1; j < tracker->count; ++j) {
            const BearingRay *b = &tracker->rays[j];
            const float difference = fabsf(remainderf(a->angle_rad - b->angle_rad, 2.0f * PI_F));
            if (fminf(difference, PI_F - difference) > a->angle_error_rad + b->angle_error_rad + margin) {
                return true;
            }
        }
    }
    return false;
}

BeaconRangeBounds bearing_range_observe(BearingRange *tracker, const BearingRangeConfig *config,
                                       const BearingRay *ray, float width, float length)
{
    const BeaconRangeBounds invalid = {0};
    if (!config->enabled || !bearing_range_config_valid(config) ||
        !isfinite(width) || !isfinite(length) || width <= 0.0f || length <= 0.0f ||
        !isfinite(ray->x_m) || !isfinite(ray->y_m) || !isfinite(ray->angle_rad) ||
        !nonnegative(ray->position_error_m) || !nonnegative(ray->angle_error_rad) ||
        ray->angle_error_rad >= PI_F / 2.0f) {
        tracker->count = 0;
        return invalid;
    }
    while (tracker->count != 0u && ray->time_ms - tracker->rays[0].time_ms > config->window_ms) {
        drop_oldest(tracker);
    }
    const bool distinct = distinct_origin(tracker, ray, config->min_baseline_m);
    if (distinct) {
        if (tracker->count == BEARING_RANGE_RAYS) {
            drop_oldest(tracker);
        }
        tracker->rays[tracker->count++] = *ray;
    }

    Polygon intersection = {.points = {{0, 0}, {width, 0}, {width, length}, {0, length}}, .count = 4};
    for (unsigned i = 0; i < tracker->count; ++i) {
        intersect_ray(&intersection, &tracker->rays[i]);
    }
    if (!distinct) {
        intersect_ray(&intersection, ray);
    }
    if (!intersection.count) {
        tracker->rays[0] = *ray;
        tracker->count = 1;
        return invalid;
    }
    if (tracker->count < BEARING_RANGE_RAYS || !enough_parallax(tracker, config->parallax_margin_rad)) {
        return invalid;
    }
    const BeaconRangeBounds bounds = interval(&intersection, ray);
    return bounds.upper_m - bounds.lower_m <= config->max_span_m ? bounds : invalid;
}
