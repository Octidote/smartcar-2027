#include "snapshot_profile.h"
#include <string.h>

_Static_assert(sizeof(SnapshotProfile) == 92 && sizeof(float) == 4, "Check PRF1 layout");
_Static_assert(BEACON_SAMPLE_HZ == 160000 && BEACON_SAMPLES == 640 && BEACON_CHANNELS == 8,
               "RAW2 sampling changed");

static ProfileObservation reading(BeaconObservation value)
{
    return (ProfileObservation){value.detected, value.bearing_rad, value.peak_counts, value.directionality};
}

bool profile_snapshot(const uint16_t *adc, const BeaconCalibration *settings,
                      uint32_t (*timer)(void), SnapshotProfile *profile)
{
    *profile = (SnapshotProfile){0};
    const unsigned end = BEACON_CHANNELS * BEACON_SAMPLES;
    bool clipped = false;
    for (unsigned i = 0; i < end + 288u * BEACON_CHANNELS; ++i) {
        if (adc[i] > BEACON_ADC_MAX) return false;
        if (i < end && (adc[i] == 0 || adc[i] == BEACON_ADC_MAX)) clipped = true;
    }
    const char *reason = "first_clipped";
    const uint32_t start = timer();
    const BeaconObservation primary = observe_scans(adc, settings);
    const uint32_t after_primary = timer();
    const BeaconObservation pooled = pool_scans(adc, settings, primary);
    const uint32_t after_pool = timer();
    const BeaconObservation confirmed = clipped ? (BeaconObservation){0} :
        confirm_carrier(adc + end, settings, pooled, &reason);
    const uint32_t finish = timer();
    profile->ticks[0] = after_primary - start;
    profile->ticks[1] = after_pool - after_primary;
    profile->ticks[2] = finish - after_pool;
    profile->stage[0] = reading(primary);
    profile->stage[1] = reading(pooled);
    profile->stage[2] = reading(confirmed);
    const size_t length = strlen(reason);
    if (length >= sizeof profile->reason) return false;
    memcpy(profile->reason, reason, length);
    /* Pair the timing record with the exact ADC payload, outside the timed region. */
    uint32_t crc = UINT32_MAX;
    for (unsigned i = 0; i < end + 288u * BEACON_CHANNELS; ++i) {
        crc ^= adc[i];
        for (unsigned j = 0; j < 16; ++j)
            crc = (crc >> 1) ^ ((crc & 1u) ? 0xedb88320u : 0u);
    }
    profile->adc_crc32 = ~crc;
    return true;
}
