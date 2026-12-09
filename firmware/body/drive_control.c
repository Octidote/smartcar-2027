#include "drive_control.h"

#include "params.h"

static bool qualified_permission(DriveControl *control, bool level, uint32_t now_ms)
{
    if (!control->sampled_permission || level != control->permission_level) {
        control->sampled_permission = true;
        control->permission_level = level;
        control->permission_since_ms = now_ms;
    }
    const bool stable = now_ms - control->permission_since_ms >= START_STABLE_MS;
    if (!level && stable) {
        control->idle_confirmed = true;
    }
    return level && stable && control->idle_confirmed;
}

static bool close_gate(const DriveOutputs *outputs)
{
    outputs->set_gate_request(outputs->context, false);
    return outputs->set_motion(outputs->context, 0.0f, 0.0f);
}

void drive_control_init(DriveControl *control, const DriveOutputs *outputs,
                        uint32_t session, uint32_t now_ms)
{
    const DriveOutputs io = *outputs;
    const bool neutral = close_gate(&io);
    io.set_heartbeat(io.context, false);
    *control = (DriveControl){.outputs = io};
    body_mission_init(&control->mission, session, now_ms);
    if (!neutral) {
        control->mission.mode = BODY_FAULT;
    }
}

BodyCommand drive_control_tick(DriveControl *control, const BodyInputs *raw_inputs, uint32_t now_ms)
{
    const DriveOutputs *io = &control->outputs;
    BodyMission *mission = &control->mission;
    const uint32_t elapsed_ms = now_ms - mission->last_tick_ms;
    BodyInputs inputs = *raw_inputs;

    if (mission->mode != BODY_STOPPED && mission->mode != BODY_FAULT &&
        !inputs.stop_requested &&
        (!inputs.drivetrain_healthy || elapsed_ms > CONTROL_MAX_INTERVAL_MS)) {
        mission->mode = BODY_FAULT;
    }

    inputs.start_permitted = qualified_permission(control, inputs.start_permitted, now_ms);
    BodyCommand command = body_mission_tick(mission, &inputs, now_ms);
    bool output_ok;
    if (command.drive_enabled) {
        output_ok = io->set_motion(io->context, command.speed_mps, command.yaw_rate_rad_s);
        if (output_ok) {
            io->set_gate_request(io->context, true);
        } else {
            (void)close_gate(io);
        }
    } else {
        output_ok = close_gate(io);
    }
    if (!output_ok && command.mode != BODY_STOPPED) {
        mission->mode = BODY_FAULT;
        mission->speed_mps = 0.0f;
        command = (BodyCommand){.mode = BODY_FAULT};
    }
    if (elapsed_ms != 0 && command.mode != BODY_STOPPED && command.mode != BODY_FAULT) {
        control->heartbeat_level = !control->heartbeat_level;
        io->set_heartbeat(io->context, control->heartbeat_level);
    }
    return command;
}
