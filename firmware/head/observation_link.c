#include "observation_link.h"

#include <math.h>

#define RAD_TO_CENTIDEG (18000.0f / 3.14159265358979323846f)

bool observation_encode(const BeaconObservation *observation, uint32_t session,
                        uint16_t sequence, uint16_t age_ms,
                        uint8_t bytes[HEAD_FRAME_SIZE])
{
    HeadFrame frame = {.session = session, .sequence = sequence, .sample_age_ms = age_ms};
    if (observation->detected && isfinite(observation->bearing_rad) &&
        isfinite(observation->directionality) && observation->directionality > 0.0f) {
        float bearing_cdeg = observation->bearing_rad * RAD_TO_CENTIDEG;
        if (fabsf(bearing_cdeg) > 18000.5f || observation->directionality > 1.0f) {
            return false;
        }
        frame.detected = true;
        frame.bearing_cdeg = (int16_t)lroundf(fmaxf(-18000.0f, fminf(18000.0f, bearing_cdeg)));
        frame.quality = (uint8_t)lroundf(fmaxf(1.0f, observation->directionality * 100.0f));
    }
    return head_frame_encode(&frame, bytes);
}

void head_capture_note_window(HeadCaptureRecovery *recovery)
{
    ++recovery->sequence;
    if (recovery->stable_windows_needed != 0u) {
        --recovery->stable_windows_needed;
    }
}

bool head_capture_note_loss(HeadCaptureRecovery *recovery)
{
    enum { REQUIRED_STABLE_WINDOWS = BEACON_SAMPLE_HZ / BEACON_SAMPLES };
    recovery->sequence = (uint16_t)(recovery->sequence + 3u);
    if (recovery->stable_windows_needed != 0u) {
        return false;
    }
    recovery->stable_windows_needed = REQUIRED_STABLE_WINDOWS;
    return true;
}

static void write_u16(uint8_t *bytes, uint16_t value)
{
    bytes[0] = (uint8_t)value;
    bytes[1] = (uint8_t)(value >> 8);
}

void beacon_diagnostics_encode(const BeaconDiagnostics *diagnostics, uint32_t window, uint16_t battery_mv,
                               uint8_t bytes[BEACON_DIAGNOSTIC_FRAME_SIZE])
{
    bytes[0] = 0xd2;
    bytes[1] = 0xa6;
    write_u16(bytes + 2, (uint16_t)window);
    write_u16(bytes + 4, (uint16_t)(window >> 16));
    for (unsigned i = 0; i < BEACON_CHANNELS; ++i) {
        const BeaconChannelReading *channel = &diagnostics->channels[i];
        uint8_t *record = bytes + 6 + i * 8;
        write_u16(record, channel->mean_counts);
        write_u16(record + 2, channel->carrier_peak_counts);
        write_u16(record + 4, channel->tone_permille);
        write_u16(record + 6, channel->rail_samples);
    }
    const unsigned crc_offset = BEACON_DIAGNOSTIC_FRAME_SIZE - 2;
    write_u16(bytes + crc_offset - 2u, battery_mv);
    write_u16(bytes + crc_offset, head_frame_crc16(bytes, crc_offset));
}
