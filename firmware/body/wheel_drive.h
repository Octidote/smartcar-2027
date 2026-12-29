#ifndef SMARTCAR_WHEEL_DRIVE_H
#define SMARTCAR_WHEEL_DRIVE_H

#include "drive_control.h"

enum { WHEEL_LEFT, WHEEL_RIGHT, WHEEL_COUNT };

typedef struct {
    float meters_per_count;
    int encoder_polarity;
    float static_effort;
    float speed_feedforward;
    float kp;
    float ki;
} WheelCalibration;

typedef struct {
    WheelCalibration calibration[WHEEL_COUNT];
    float forward_scale;
    float yaw_arm_m;
    float max_wheel_mps;
    float max_feedback_mps;
    float max_effort;
    float wheel_accel_mps2;
    /* Zero uses the standard timeout. Calibrated builds can allow a longer coast. */
    uint32_t reverse_timeout_ms;
} WheelDriveConfig;

typedef struct {
    uint32_t time_ms;
    uint32_t counts[WHEEL_COUNT];
    bool valid;
} WheelEncoders;

typedef struct {
    uint32_t time_ms;
    uint32_t elapsed_ms;
    float travel_m[WHEEL_COUNT];
} WheelTravel;

typedef struct {
    void *context;
    void (*set_gate_request)(void *context, bool enabled);
    /* Apply signed normalized requests atomically. The power stage owns current
     * limiting, electrical dead time and the hardware cutoff. Zero coasts. */
    bool (*set_effort)(void *context, float left, float right);
    void (*set_heartbeat)(void *context, bool level);
} WheelBoard;

typedef enum {
    WHEEL_FAULT_NONE,
    WHEEL_FAULT_CONFIG,
    WHEEL_FAULT_ENCODER,
    WHEEL_FAULT_REVERSE_TIMEOUT,
    WHEEL_FAULT_LEFT_STALL,
    WHEEL_FAULT_RIGHT_STALL,
    WHEEL_FAULT_OUTPUT,
    WHEEL_FAULT_LEFT_WRONG_DIRECTION,
    WHEEL_FAULT_RIGHT_WRONG_DIRECTION,
} WheelFault;

typedef struct {
    float speed_mps;
    float target_mps;
    float integral;
    float sample_travel_m;
    float requested_travel_without_progress_m;
    float travel_behind_furthest_m;
    uint32_t stall_ms;
    uint32_t no_progress_ms;
#if defined(RT1186_INTERLOCK_C) && (defined(RT1186_POWERED_NAVIGATION) || defined(RT1186_WHEEL_LOOP_BENCH))
    float peer_travel_m;
#endif
    uint32_t wrong_direction_ms;
    uint32_t last_drive_ms;
    int last_direction;
    bool coasting_to_lower_target;
} WheelLoop;

typedef struct {
    DriveControl drive;
    WheelDriveConfig config;
    WheelBoard board;
    WheelEncoders last_sample;
    WheelLoop wheel[WHEEL_COUNT];
    WheelFault fault;
    uint32_t elapsed_ms;
    uint32_t now_ms;
    uint32_t reverse_wait_ms;
    bool coasting_to_lower_targets;
    bool observed;
} WheelDrive;

/* Call with the hardware gate off and an already captured encoder baseline.
 * Use a new session on each reset. Keep the WheelDrive object at this address. */
bool wheel_drive_init(WheelDrive *drive, const WheelDriveConfig *config, const WheelBoard *board,
                      const WheelEncoders *baseline, uint32_t session, uint32_t now_ms);

/* Receive beacons with body_mission_receive(&drive->drive.mission, ...) in
 * the same control task. Pass a fresh sample from both counters each tick. */
BodyCommand wheel_drive_tick(WheelDrive *drive, const BodyInputs *inputs,
                             const WheelEncoders *sample, uint32_t now_ms);

/* Use the two-phase entry when localization needs this tick's validated wheel
 * travel. Observe once, then commit with the same control timestamp. */
bool wheel_drive_observe(WheelDrive *drive, const WheelEncoders *sample,
                         uint32_t now_ms, WheelTravel *travel);
BodyCommand wheel_drive_commit(WheelDrive *drive, const BodyInputs *inputs, uint32_t now_ms);

/* Fixture-only wheel-speed step. The caller owns enable and the hard time limit.
 * Feedback/output faults close the gate. Do not mix this with mission ticks. */
bool wheel_drive_track(WheelDrive *drive, const WheelEncoders *sample, float left_mps,
                       float right_mps, uint32_t now_ms);

#endif
