#ifndef SMARTCAR_HEAD_BATTERY_H
#define SMARTCAR_HEAD_BATTERY_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t estimated_mv;
    uint8_t consecutive_low;
    bool started;
    bool tripped;
} HeadBattery;

/* Zero-initialize at power-up. An invalid reading or tripped supply blocks observations. */
bool head_battery_update(HeadBattery *battery, bool valid, uint16_t adc_counts);

#endif
