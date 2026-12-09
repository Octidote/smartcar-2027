#include "head_battery.h"

enum {
    ADC_STEPS = 4096,
    REFERENCE_MV = 3300,
    DIVIDER_INVERSE = 2,
    START_MIN_MV = 3450,
    RUN_MIN_MV = 3300,
    MAX_MV = 4400,
    LOW_READINGS_TO_TRIP = 3,
};

bool head_battery_update(HeadBattery *battery, bool valid, uint16_t adc_counts)
{
    if (battery->tripped) {
        return false;
    }
    if (!valid || adc_counts >= ADC_STEPS) {
        battery->estimated_mv = 0;
        battery->tripped = true;
        return false;
    }
    battery->estimated_mv = (uint16_t)(((uint32_t)adc_counts * REFERENCE_MV * DIVIDER_INVERSE + ADC_STEPS / 2u) /
                                       ADC_STEPS);
    if (battery->estimated_mv > MAX_MV || (!battery->started && battery->estimated_mv < START_MIN_MV)) {
        battery->tripped = true;
        return false;
    }
    battery->started = true;
    if (battery->estimated_mv < RUN_MIN_MV) {
        battery->tripped = ++battery->consecutive_low >= LOW_READINGS_TO_TRIP;
    } else {
        battery->consecutive_low = 0;
    }
    return !battery->tripped;
}
