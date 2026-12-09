#ifndef SMARTCAR_DRIVE_CONTROL_H
#define SMARTCAR_DRIVE_CONTROL_H

#include "mission.h"

typedef struct {
    void *context;
    void (*set_gate_request)(void *context, bool enabled);
    bool (*set_motion)(void *context, float speed_mps, float yaw_rate_rad_s);
    void (*set_heartbeat)(void *context, bool level);
} DriveOutputs;

typedef struct {
    BodyMission mission;
    DriveOutputs outputs;
    uint32_t permission_since_ms;
    bool sampled_permission;
    bool permission_level;
    bool idle_confirmed;
    bool heartbeat_level;
} DriveControl;

/* Reinitialize only with the motor gate physically off and a new run/session.
 * All three output functions must be provided and nonblocking. A failed nonzero
 * set_motion must leave the previous setpoints intact. */
void drive_control_init(DriveControl *control, const DriveOutputs *outputs,
                        uint32_t session, uint32_t now_ms);

/* Receive observations through body_mission_receive(&control->mission, ...).
 * Call it and this function from the same control task. Inputs come from the
 * board adapter, with any asynchronous hardware stop event already latched. */
BodyCommand drive_control_tick(DriveControl *control, const BodyInputs *raw_inputs, uint32_t now_ms);

#endif
