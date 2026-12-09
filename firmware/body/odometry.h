#ifndef SMARTCAR_ODOMETRY_H
#define SMARTCAR_ODOMETRY_H

#include "imu.h"
#include "wheel_drive.h"

typedef struct {
    ImuSample imu;
    uint32_t time_ms;
} TimedImu;

typedef struct {
    float x_m;
    float y_m;
    float heading_rad;
    float position_error_m;
    float heading_error_rad;
} FieldPose;

typedef struct {
    float gyro_bias_rad_s[3];
    float gyro_rate_error_rad_s;
    float gyro_scale_error;
    float distance_error_per_m;
    float residual_drift_mps;
    float slip_disagreement_rad_s;
    float slip_drift_mps;
    float max_position_error_m;
    float max_heading_error_rad;
    /* Zero uses the full radial translation bound on both field axes.
     * Positive values bound lateral error per metre relative to wheel travel. */
    float lateral_error_per_m;
    /* Opt in only when the scale error is constant over the run.
     * All time-varying rate error must fit gyro_rate_error_rad_s. */
    bool constant_gyro_scale;
    /* Optional fixed wheel-to-ground scale bound. When set, the distance
     * error per metre covers the remaining time-varying wheel error. */
    float constant_wheel_scale_error;
    /* Optional integral bound on the position effect of rate errors. */
    bool bound_gyro_rate_by_displacement;
} OdometryLimits;

typedef enum {
    ODOM_UNANCHORED,
    ODOM_VALID,
    ODOM_SENSOR_FAULT,
    ODOM_ERROR_LIMIT
} OdometryStatus;

typedef struct {
    double time_s;
    double x_m, y_m, mean_x_m, mean_y_m;
    double variance_x_m2_s, variance_y_m2_s;
    double segment_error_m_s;
    double rotation_remainder_m;
} OdometryRateIntegral;

typedef struct {
    FieldPose pose;
    OdometryLimits limits;
    uint32_t last_wheel_ms;
    uint32_t last_imu_ms;
    uint32_t last_gravity_ms;
    float up[3];
    float x_error_m;
    float y_error_m;
    float yaw_rate_rad_s;
    float yaw_disagreement_rad_s;
    float signed_gyro_turn_rad;
    float gyro_rate_error_rad;
    float start_heading_error_rad;
    float start_x_m;
    float start_y_m;
    float scale_sensitivity_x_m;
    float scale_sensitivity_y_m;
    float independent_radial_error_m;
    float independent_x_error_m;
    float independent_y_error_m;
    OdometryRateIntegral rate_integral;
    float integral_radial_error_m, integral_x_error_m, integral_y_error_m;
    OdometryStatus status;
} FieldOdometry;

/* The anchor is measured in field coordinates while the vehicle is stopped.
 * The IMU adapter uses body coordinates +X forward, +Y left, +Z up. */
bool odometry_init(FieldOdometry *odom, const OdometryLimits *limits, const FieldPose *anchor,
                   const TimedImu *imu, uint32_t wheel_ms, uint32_t now_ms);
bool odometry_update(FieldOdometry *odom, const WheelDriveConfig *drive, const WheelTravel *travel,
                     const TimedImu *imu, uint32_t now_ms);

#endif
