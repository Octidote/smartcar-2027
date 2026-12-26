#ifndef SMARTCAR_SNAPSHOT_PROFILE_H
#define SMARTCAR_SNAPSHOT_PROFILE_H

#include "beacon.h"

typedef struct {
    uint32_t detected;
    float bearing_rad, peak_counts, directionality;
} ProfileObservation;

typedef struct {
    uint32_t ready;
    uint32_t ticks[3];
    ProfileObservation stage[3];
    char reason[24];
    uint32_t adc_crc32;
} SnapshotProfile;

/* Only after DMA has stopped. Samples are scan-major, first 640 then 288.
 * The caller publishes ready last, after the profile is in SWD memory. */
bool profile_snapshot(const uint16_t *adc, const BeaconCalibration *settings,
                      uint32_t (*timer)(void), SnapshotProfile *profile);
BeaconObservation observe_scans(const uint16_t *adc, const BeaconCalibration *settings);
BeaconObservation pool_scans(const uint16_t *adc, const BeaconCalibration *settings, BeaconObservation primary);
BeaconObservation confirm_carrier(const uint16_t *data, const BeaconCalibration *settings,
                                  BeaconObservation first, const char **reason);
#endif
