#ifndef SMARTCAR_FIELD_LIMIT_H
#define SMARTCAR_FIELD_LIMIT_H

typedef struct {
    float width_m;
    float length_m;
    float footprint_m;
    float position_margin_m;
    float stop_latency_s;
    float brake_mps2;
    float max_speed_mps;
} FieldLimit;

/* Centre position in the surveyed field. Result is a speed ceiling in m/s. */
float field_speed_limit(const FieldLimit *limit, float x_m, float y_m);
float field_speed_limit_with_error(const FieldLimit *limit, float x_m, float y_m,
                                   float x_error_m, float y_error_m);
/* deviation_rad bounds the direction of translation throughout latency and
 * braking, including heading uncertainty, turning, and lateral slip.
 * The heading is normalized to [-pi, pi]; otherwise use the all-direction limit. */
float field_speed_limit_with_heading(const FieldLimit *limit, float x_m, float y_m,
                                     float x_error_m, float y_error_m, float heading_rad,
                                     float deviation_rad);

#endif
