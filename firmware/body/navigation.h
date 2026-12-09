#ifndef SMARTCAR_NAVIGATION_H
#define SMARTCAR_NAVIGATION_H

#include "field_limit.h"
#include "beacon_range.h"
#include "odometry.h"
#include "params.h"

enum { HEADING_HISTORY_SAMPLES = HEAD_MAX_SAMPLE_AGE_MS * 1000 / CTRL_TASK_US + 3 };

typedef struct {
    bool use_history;
    float head_to_body_yaw_rad;
    uint16_t transport_ms;
    uint16_t transport_uncertainty_ms;
} HeadTiming;

typedef struct {
    FieldLimit field;
    OdometryLimits odometry;
    float speed_error_mps;
    HeadTiming head_timing;
    /* Zero speeds/range error select defaults. Navigation uses field braking and latency. */
    BodyApproachLimits approach;
    BearingRangeConfig bearing_range;
    /* Leave zero for all-direction braking. Positive values require a tested
     * bound on travel-direction change/slip through the entire stop. */
    float stop_direction_deviation_rad;
    bool interior_arc;
    bool preserve_lock_on_overspeed;
} NavigationConfig;

typedef struct {
    uint32_t time_ms;
    float yaw_rad;
} HeadingSample;

typedef struct {
    WheelDrive wheels;
    FieldOdometry odometry;
    NavigationConfig config;
    float safe_speed_mps;
    bool field_overspeed;
    HeadingSample headings[HEADING_HISTORY_SAMPLES];
    unsigned next_heading;
    unsigned heading_count;
    bool head_reference_valid;
    float head_to_body_now_rad;
    float head_timing_error_rad;
    float steering_bias_rad;
    BearingRange bearing_tracker;
    BeaconRangeBounds estimated_range;
    BeaconRangeBounds last_bearing_range;
    uint32_t range_update_ms;
    uint32_t range_lock_epoch;
    uint16_t range_sequence;
    bool range_has_sequence;
} BodyNavigation;

/* Reinitialization requires a stationary surveyed anchor and the physical
 * motor gate off. Beacon frames go to nav->wheels.drive.mission. */
bool navigation_init(BodyNavigation *nav, const NavigationConfig *config,
                     const FieldPose *anchor, const WheelDriveConfig *wheels,
                     const WheelBoard *board, const WheelEncoders *encoders,
                     const TimedImu *imu, uint32_t session, uint32_t now_ms);
/* With history enabled, use a wheel snapshot taken at now_ms. The mounting yaw
 * and measured transport delay come from config; reference_valid still gates use. */
BodyCommand navigation_tick(BodyNavigation *nav, const BodyInputs *raw_inputs,
                            const WheelEncoders *encoders, const TimedImu *imu, uint32_t now_ms);

#endif
