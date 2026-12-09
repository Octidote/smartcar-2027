#ifndef SMARTCAR_OBSERVATION_LINK_H
#define SMARTCAR_OBSERVATION_LINK_H

#include "beacon.h"
#include "head_link.h"

/* The photodiode array estimates bearing only. Range zero means unavailable. */
bool observation_encode(const BeaconObservation *observation, uint32_t session,
                        uint16_t sequence, uint16_t age_ms,
                        uint8_t bytes[HEAD_FRAME_SIZE]);

typedef struct {
    uint16_t sequence;
    uint16_t stable_windows_needed;
} HeadCaptureRecovery;

/* Keep the same session when restarting only the ADC and DMA. */
void head_capture_note_window(HeadCaptureRecovery *recovery);
/* Advance past the receiver's single-packet loss tolerance. Return true when
 * the bench may restart acquisition, even if the loss frame was dropped. */
bool head_capture_note_loss(HeadCaptureRecovery *recovery);

/* Separate UART-only format for optical calibration, with eight readings in ADC order. */
enum { BEACON_DIAGNOSTIC_FRAME_SIZE = 2 + 4 + BEACON_CHANNELS * 8 + 2 + 2 };
void beacon_diagnostics_encode(const BeaconDiagnostics *diagnostics, uint32_t window, uint16_t battery_mv,
                               uint8_t bytes[BEACON_DIAGNOSTIC_FRAME_SIZE]);

#endif
