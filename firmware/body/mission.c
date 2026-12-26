#include "mission.h"

#include "params.h"

#include <math.h>

#define PI_F 3.14159265358979323846f
#define CENTIDEG_TO_RAD (PI_F / 18000.0f)

_Static_assert(HEAD_BOOT_QUIET_MS > (unsigned)HEAD_MAX_SAMPLE_AGE_MS,
               "Head boot quiet time must exceed the complete observation age budget");

bool body_mission_head_current(const BodyMission *mission, uint32_t now_ms)
{
    const uint32_t elapsed_ms = now_ms - mission->received_ms;
    return mission->recent_frame && elapsed_ms < HEAD_LINK_TIMEOUT_MS &&
           elapsed_ms + mission->received.sample_age_ms + mission->head_transport_bound_ms < HEAD_MAX_SAMPLE_AGE_MS;
}

static void clear_head_lock(BodyMission *mission)
{
    if (mission->lock_frames >= HEAD_LOCK_FRAMES) {
        ++mission->head_lock_epoch;
    }
    mission->lock_frames = 0;
}

void body_mission_head_link_error(BodyMission *mission)
{
    mission->recent_frame = false;
    clear_head_lock(mission);
}

static bool bearing_is_continuous(int16_t previous, int16_t current)
{
    const int32_t difference = (int32_t)current - previous;
    const int32_t delta = difference < 0 ? -difference : difference;
    return delta <= HEAD_LOCK_MAX_CHANGE_CDEG ||
           36000 - delta <= HEAD_LOCK_MAX_CHANGE_CDEG;
}

void body_mission_init(BodyMission *mission, uint32_t session, uint32_t now_ms)
{
    *mission = (BodyMission){.session = session, .last_tick_ms = now_ms, .mode = BODY_WAIT_START,
        .approach = {.no_range_mps = BODY_UNRANGED_SPEED_MPS, .crossing_mps = BODY_CROSSING_SPEED_MPS,
                     .brake_mps2 = BODY_BRAKE_MPS2, .accel_mps2 = BODY_ACCEL_MPS2}};
}

bool body_mission_set_approach(BodyMission *mission, const BodyApproachLimits *limits)
{
    if (mission->mode != BODY_WAIT_START || mission->seen_disarmed || mission->has_sequence ||
        !isfinite(limits->no_range_mps) || limits->no_range_mps <= 0.0f ||
        !isfinite(limits->crossing_mps) || limits->crossing_mps <= 0.0f ||
        !isfinite(limits->range_error_m) || limits->range_error_m < 0.0f ||
        !isfinite(limits->brake_mps2) || limits->brake_mps2 < 0.0f ||
        !isfinite(limits->stop_latency_s) || limits->stop_latency_s < 0.0f ||
        !isfinite(limits->accel_mps2) || limits->accel_mps2 < 0.0f) {
        return false;
    }
    mission->approach = *limits;
    if (mission->approach.brake_mps2 == 0.0f) {
        mission->approach.brake_mps2 = BODY_BRAKE_MPS2;
    }
    if (mission->approach.accel_mps2 == 0.0f) {
        mission->approach.accel_mps2 = BODY_ACCEL_MPS2;
    }
    return true;
}

bool body_mission_receive(BodyMission *mission, const uint8_t *bytes,
                          size_t length, uint32_t received_ms)
{
    HeadFrame candidate;
    if (!head_frame_decode(bytes, length, &candidate) || candidate.session != mission->session) {
        return false;
    }
    uint16_t advance = 1u;
    uint32_t receive_gap_ms = 0u;
    if (mission->has_sequence) {
        advance = (uint16_t)(candidate.sequence - mission->received.sequence);
        receive_gap_ms = received_ms - mission->received_ms;
        if (advance == 0 || advance >= 0x8000u ||
            receive_gap_ms > UINT32_MAX / 2u) {
            return false;
        }
    }
    if ((uint32_t)candidate.sample_age_ms + mission->head_transport_bound_ms >= HEAD_MAX_SAMPLE_AGE_MS) {
        body_mission_head_link_error(mission);
        return false;
    }

    /* Acquire on adjacent samples. With an established lock, tolerate one
     * lost packet while the latest bearing remains fresh and continuous. */
    const bool continuous_sequence = advance == 1u ||
        (advance == 2u && !mission->last_sequence_had_gap && mission->lock_frames >= HEAD_LOCK_FRAMES);
    /* Reject closely spaced frames even when a radio releases them across ticks.
     * The head generates a fresh window every 4 ms. */
    const bool continuous_time = receive_gap_ms >= HEAD_LOCK_MIN_INTERVAL_MS &&
        receive_gap_ms + mission->received.sample_age_ms > candidate.sample_age_ms;
    const bool continue_lock = continuous_sequence && continuous_time && body_mission_head_current(mission, received_ms) &&
        bearing_is_continuous(mission->received.bearing_cdeg, candidate.bearing_cdeg);
    if (!continue_lock || !candidate.detected || candidate.quality < HEAD_MIN_QUALITY) {
        clear_head_lock(mission);
    }
    if (candidate.detected && candidate.quality >= HEAD_MIN_QUALITY &&
        mission->lock_frames < HEAD_LOCK_FRAMES) {
        ++mission->lock_frames;
    }
    mission->received = candidate;
    mission->received_ms = received_ms;
    mission->last_sequence_had_gap = advance != 1u;
    mission->has_sequence = true;
    mission->recent_frame = true;
    return true;
}

bool body_mission_set_head_transport(BodyMission *mission, uint32_t transport_bound_ms)
{
    if (mission->mode != BODY_WAIT_START || mission->seen_disarmed || mission->has_sequence ||
        transport_bound_ms >= HEAD_MAX_SAMPLE_AGE_MS) {
        return false;
    }
    mission->head_transport_bound_ms = (uint16_t)transport_bound_ms;
    return true;
}

static BodyCommand hold(BodyMission *mission, BodyMode mode)
{
    mission->mode = mode;
    mission->speed_mps = 0.0f;
    return (BodyCommand){.mode = mode};
}

static float approach_cap(const BodyApproachLimits *limits, float range_lower_m)
{
    const float distance = fmaxf(0.0f, range_lower_m - BODY_APPROACH_RADIUS_M);
    const float crossing = limits->crossing_mps;
    /* Allow reaction travel before slowing to the crossing speed. */
    const float after_delay = fmaxf(0.0f, distance - crossing * limits->stop_latency_s);
    const float energy = 2.0f * limits->brake_mps2 * after_delay;
    const float slope = crossing + limits->brake_mps2 * limits->stop_latency_s;
    return crossing + energy / (sqrtf(slope * slope + energy) + slope);
}

BodyCommand body_mission_tick(BodyMission *mission, const BodyInputs *inputs,
                              uint32_t now_ms)
{
    const uint32_t tick_ms = now_ms - mission->last_tick_ms;
    mission->last_tick_ms = now_ms;
    if (!body_mission_head_current(mission, now_ms)) {
        body_mission_head_link_error(mission);
    }
    if (mission->approach_lock_epoch != mission->head_lock_epoch) {
        /* A fresh lock may be another lamp. Drop the old cap and restart the
         * speed ramp even when the receive task reacquired between ticks. */
        mission->approach_lock_epoch = mission->head_lock_epoch;
        mission->last_ranged_cap_mps = 0.0f;
        mission->speed_mps = 0.0f;
    }
    if (mission->mode == BODY_FAULT || mission->mode == BODY_STOPPED) {
        return hold(mission, mission->mode);
    }
    if (inputs->stop_requested) {
        return hold(mission, BODY_STOPPED);
    }
    if (!inputs->start_permitted) {
        mission->seen_disarmed = true;
        /* Wait for fresh optical frames after the referee grants start. */
        clear_head_lock(mission);
        return hold(mission, mission->mode == BODY_WAIT_START ? BODY_WAIT_START : BODY_STOPPED);
    }
    if (!mission->seen_disarmed) {
        return hold(mission, BODY_WAIT_START);
    }
    if (!inputs->drivetrain_healthy || tick_ms > CONTROL_MAX_INTERVAL_MS) {
        return hold(mission, BODY_FAULT);
    }
    if (mission->mode == BODY_WAIT_START) {
        clear_head_lock(mission);
        return hold(mission, BODY_WAIT_BEACON);
    }
    if (!inputs->reference_valid || !isfinite(inputs->head_sample_to_body_now_rad) ||
        !isfinite(inputs->speed_ceiling_mps) || inputs->speed_ceiling_mps <= 0.0f) {
        if (!(inputs->preserve_lock_on_speed_hold && inputs->reference_valid &&
              isfinite(inputs->head_sample_to_body_now_rad) && inputs->speed_ceiling_mps == 0.0f &&
              mission->lock_frames >= HEAD_LOCK_FRAMES)) {
            clear_head_lock(mission);
        }
        return hold(mission, mission->ever_tracked ? BODY_HOLD : BODY_WAIT_BEACON);
    }
    if (mission->lock_frames < HEAD_LOCK_FRAMES) {
        return hold(mission, mission->ever_tracked ? BODY_HOLD : BODY_WAIT_BEACON);
    }

    const float unwrapped = (float)mission->received.bearing_cdeg * CENTIDEG_TO_RAD +
                            inputs->head_sample_to_body_now_rad;
    const float bias = isfinite(inputs->steering_bias_rad) ? inputs->steering_bias_rad : 0.0f;
    const float error = remainderf(unwrapped + bias, 2.0f * PI_F);
    const float yaw_rate = fmaxf(-BODY_MAX_YAW_RAD_S,
                                fminf(BODY_MAX_YAW_RAD_S, BODY_YAW_GAIN_PER_S * error));
    mission->ever_tracked = true;
    const float alignment_limit = mission->mode == BODY_ALIGN
        ? BODY_ALIGNMENT_RESUME_RAD : BODY_ALIGNMENT_LIMIT_RAD;

    /* A range received while turning still belongs to this lock when
     * translation resumes, even if the next observation is bearing-only. */
    const bool direct_range = mission->received.range_mm != 0;
    const bool local_range = !direct_range && inputs->local_range_valid;
    const bool ranged = direct_range || local_range;
    float speed_cap = mission->approach.no_range_mps;
    if (!ranged && mission->approach.limit_unranged_to_crossing) {
        speed_cap = fminf(speed_cap, mission->approach.crossing_mps);
    }
    if (ranged) {
        const float range_m = direct_range
            ? (float)mission->received.range_mm * 0.001f - mission->approach.range_error_m - inputs->range_motion_margin_m
            : inputs->local_range_lower_m;
        if (!isfinite(range_m) ||
            (direct_range && inputs->range_motion_margin_m < 0.0f) ||
            (local_range && range_m < 0.0f)) {
            clear_head_lock(mission);
            return hold(mission, BODY_HOLD);
        }
        speed_cap = approach_cap(&mission->approach, range_m);
        if (!isfinite(speed_cap)) {
            clear_head_lock(mission);
            return hold(mission, BODY_HOLD);
        }
        if (local_range) {
            speed_cap = fminf(speed_cap, mission->approach.no_range_mps);
        }
        mission->last_ranged_cap_mps = speed_cap;
        mission->last_range_lower_m = range_m;
        mission->last_range_ms = now_ms;
    } else if (mission->last_ranged_cap_mps > 0.0f) {
        /* Shrink the cached distance even across a temporary hold. Without a
         * closing-speed bound, use the crossing cap immediately. */
        const float closing = inputs->range_closing_speed_bound_mps;
        const float elapsed_s = (float)(now_ms - mission->last_range_ms) * 0.001f;
        const float range_lower = isfinite(closing) && closing > 0.0f
            ? mission->last_range_lower_m - closing * elapsed_s : 0.0f;
        speed_cap = fminf(speed_cap, approach_cap(&mission->approach, range_lower));
        speed_cap = fminf(speed_cap, mission->last_ranged_cap_mps);
        mission->last_ranged_cap_mps = speed_cap;
    }
    if (fabsf(error) >= alignment_limit) {
        mission->speed_mps = 0.0f;
        mission->mode = BODY_ALIGN;
        return (BodyCommand){.mode = BODY_ALIGN, .drive_enabled = true,
                             .yaw_rate_rad_s = yaw_rate};
    }
    const float target = fminf(inputs->speed_ceiling_mps, speed_cap) * cosf(error);
    const float next_speed = mission->speed_mps + mission->approach.accel_mps2 * ((float)tick_ms * 0.001f);
    mission->speed_mps = fminf(next_speed, target);
    mission->mode = BODY_APPROACH;
    return (BodyCommand){.mode = BODY_APPROACH, .drive_enabled = true,
                         .speed_mps = mission->speed_mps, .yaw_rate_rad_s = yaw_rate,
                         .approach_cap_mps = speed_cap, .ranged_approach = ranged,
                         .local_range_approach = local_range};
}
