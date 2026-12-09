#ifndef SMARTCAR_MCXA153_CAPTURE_H
#define SMARTCAR_MCXA153_CAPTURE_H

#include "beacon.h"

/* Call after board clock and power setup. This driver owns ADC0, CTIMER0,
 * CTIMER2 and DMA0 channel 0. It reads the caller's free-running SysTick for stamps. */
bool mcxa153_capture_start(void);
void mcxa153_capture_stop(void);

/* Read only between optical windows, with acquisition stopped. */
bool mcxa153_capture_read_battery(uint16_t *adc_counts);

/* Call in foreground more often than every 200 us. A discarded window stops
 * acquisition; restart explicitly after recording the failure. Optional
 * diagnostics and optional window end stamp are valid only on BEACON_WINDOW_READY. */
BeaconCaptureStatus mcxa153_capture_poll(const BeaconCalibration *calibration,
                                         BeaconObservation *observation, BeaconDiagnostics *diagnostics,
                                         uint32_t *window_end_cycles);

#endif
