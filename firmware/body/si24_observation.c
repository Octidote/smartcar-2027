#include "si24_observation.h"
#include "params.h"

Si24Result si24_observation_step(Si24Link *link, BodyMission *mission)
{
    if (!mission) return SI24_FAULT;
    if (mission->head_transport_bound_ms < SI24_MIN_BENCH_BOUND_MS ||
        mission->head_transport_bound_ms >= HEAD_MAX_SAMPLE_AGE_MS) {
        body_mission_head_link_error(mission);
        return SI24_FAULT;
    }
    uint8_t bytes[HEAD_FRAME_SIZE];
    uint32_t received_ms;
    Si24Result result = si24_poll(link, bytes, &received_ms);
    if (result == SI24_FRAME && !body_mission_receive(mission, bytes, sizeof bytes, received_ms)) {
        result = SI24_GAP;
    }
    if (result == SI24_GAP || result == SI24_FAULT) body_mission_head_link_error(mission);
    return result;
}
