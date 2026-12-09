#ifndef SMARTCAR_MISSION_H
#define SMARTCAR_MISSION_H

#include "head_link.h"

typedef enum {
    BODY_WAIT_START,
    BODY_WAIT_BEACON,
    BODY_ALIGN,
    BODY_APPROACH,
    BODY_HOLD,
    BODY_STOPPED,
    BODY_FAULT
} BodyMode;

typedef struct {
    float no_range_mps;
    float crossing_mps;
    float range_error_m;
    float brake_mps2;
    float stop_latency_s;
    float accel_mps2;
    bool limit_unranged_to_crossing;
} BodyApproachLimits;

typedef struct {
    bool start_permitted;
    bool stop_requested;
    bool drivetrain_healthy;
    bool reference_valid;
    float head_sample_to_body_now_rad;
    float speed_ceiling_mps;
    float range_motion_margin_m;
    /* Upper bound across the entire range outage. Zero selects the crossing cap. */
    float range_closing_speed_bound_mps;
    bool local_range_valid;
    float local_range_lower_m;
    /* Steering bias in field-aware navigation. Range uses the real observation. */
    float steering_bias_rad;
    /* Navigation may preserve an established optical lock during a speed-only hold. */
    bool preserve_lock_on_speed_hold;
} BodyInputs;

typedef struct {
    BodyMode mode;
    bool drive_enabled;
    float speed_mps;
    float yaw_rate_rad_s;
    float approach_cap_mps;
    bool ranged_approach;
    bool local_range_approach;
} BodyCommand;

typedef struct {
    uint32_t session;
    uint32_t received_ms;
    uint32_t last_tick_ms;
    uint32_t head_lock_epoch;
    uint32_t approach_lock_epoch;
    HeadFrame received;
    BodyMode mode;
    uint16_t head_transport_bound_ms;
    uint8_t lock_frames;
    bool seen_disarmed;
    bool ever_tracked;
    bool has_sequence;
    bool recent_frame;
    bool last_sequence_had_gap;
    float speed_mps;
    float last_ranged_cap_mps;
    float last_range_lower_m;
    uint32_t last_range_ms;
    BodyApproachLimits approach;
} BodyMission;

/* Reinitialize only with the physical motor gate off. Use a new session per run. */
void body_mission_init(BodyMission *mission, uint32_t session, uint32_t now_ms);

/* Optional local settings before arming or reception. Zero brake uses the default. */
bool body_mission_set_approach(BodyMission *mission, const BodyApproachLimits *limits);

/* Set the measured transmit-to-receive bound before arming or reception. */
bool body_mission_set_head_transport(BodyMission *mission, uint32_t transport_bound_ms);

/* Call in the control task. received_ms is local arrival time, not time of decoding. */
bool body_mission_receive(BodyMission *mission, const uint8_t *bytes,
                          size_t length, uint32_t received_ms);

bool body_mission_head_current(const BodyMission *mission, uint32_t now_ms);

/* A transport fault invalidates the observation and any established lock. */
void body_mission_head_link_error(BodyMission *mission);

/* The stop input is in addition to a hardware motor gate controlled by race/driver stop. */
BodyCommand body_mission_tick(BodyMission *mission, const BodyInputs *inputs,
                              uint32_t now_ms);

#endif
