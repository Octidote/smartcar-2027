#ifndef SMARTCAR_SI24_OBSERVATION_H
#define SMARTCAR_SI24_OBSERVATION_H

#include "mission.h"
#include "si24_link.h"

/* Single owner, same millisecond clock as body_mission_tick. SI24_FRAME
 * means the mission accepted a packet, not that optical lock is established. */
Si24Result si24_observation_step(Si24Link *link, BodyMission *mission);

#endif
