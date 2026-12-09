#ifndef SMARTCAR_BEACON_RANGE_H
#define SMARTCAR_BEACON_RANGE_H

#include <stdbool.h>
#include <stdint.h>

enum { BEARING_RANGE_RAYS = 3 };

typedef struct {
    bool enabled;
    bool use_for_speed;
    float optical_error_rad;
    float optical_offset_m;
    float min_baseline_m;
    float parallax_margin_rad;
    float max_span_m;
    uint32_t window_ms;
} BearingRangeConfig;

typedef struct {
    float x_m;
    float y_m;
    float angle_rad;
    float position_error_m;
    float angle_error_rad;
    uint32_t time_ms;
} BearingRay;

typedef struct {
    BearingRay rays[BEARING_RANGE_RAYS];
    unsigned count;
} BearingRange;

typedef struct {
    bool valid;
    float lower_m;
    float upper_m;
} BeaconRangeBounds;

bool bearing_range_config_valid(const BearingRangeConfig *config);
/* Retain distinct origins and evaluate the latest ray as an association check,
 * even when it is too close to the previous origin to use as a baseline. */
BeaconRangeBounds bearing_range_observe(BearingRange *tracker, const BearingRangeConfig *config,
                                       const BearingRay *ray, float field_width_m, float field_length_m);

#endif
