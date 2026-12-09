#ifndef SMARTCAR_RT1186_ENCODERS_H
#define SMARTCAR_RT1186_ENCODERS_H

#include "wheel_drive.h"

bool rt1186_encoders_init(void);

/* Read both FRDM counters in the same control tick. The mask uses WHEEL_LEFT
 * and WHEEL_RIGHT bit positions and reports channels with a phase error. */
WheelEncoders rt1186_encoders_sample(uint32_t time_ms, uint32_t *phase_error_mask);

#endif
