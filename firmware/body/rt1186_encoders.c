#include "rt1186_encoders.h"

#include "fsl_eqdc.h"
#include "fsl_iomuxc.h"
#include "fsl_xbar.h"

static EQDC_Type *const counters[WHEEL_COUNT] = {
    [WHEEL_LEFT] = EQDC1,
    [WHEEL_RIGHT] = EQDC2,
};

bool rt1186_encoders_init(void)
{
    CLOCK_EnableClock(kCLOCK_Iomuxc1);
    XBAR_Init(kXBAR_DSC1);

    /* The XBAR pads must be inputs, including after a debugger reload. */
    const uint32_t pad_directions = BLK_CTRL_WAKEUPMIX_XBAR_DIR_CTRL1_IOMUXC_XBAR_DIR_SEL_6_MASK |
                                    BLK_CTRL_WAKEUPMIX_XBAR_DIR_CTRL1_IOMUXC_XBAR_DIR_SEL_7_MASK |
                                    BLK_CTRL_WAKEUPMIX_XBAR_DIR_CTRL1_IOMUXC_XBAR_DIR_SEL_8_MASK |
                                    BLK_CTRL_WAKEUPMIX_XBAR_DIR_CTRL1_IOMUXC_XBAR_DIR_SEL_9_MASK;
    BLK_CTRL_WAKEUPMIX->XBAR_DIR_CTRL1 &= ~pad_directions;
    IOMUXC_SetPinMux(IOMUXC_GPIO_EMC_B1_02_XBAR1_XBAR_INOUT06, 1u); /* J1-3, left A */
    IOMUXC_SetPinMux(IOMUXC_GPIO_EMC_B1_03_XBAR1_XBAR_INOUT07, 1u); /* J1-1, left B */
    IOMUXC_SetPinMux(IOMUXC_GPIO_EMC_B1_04_XBAR1_XBAR_INOUT08, 1u); /* J3-8, right A */
    IOMUXC_SetPinMux(IOMUXC_GPIO_EMC_B1_05_XBAR1_XBAR_INOUT09, 1u); /* J3-5, right B */
    if (XBAR_SetSignalsConnection(kXBAR1_InputIomuxXbarInout06, kXBAR1_OutputEqdc1Phasea) != kStatus_Success ||
        XBAR_SetSignalsConnection(kXBAR1_InputIomuxXbarInout07, kXBAR1_OutputEqdc1Phaseb) != kStatus_Success ||
        XBAR_SetSignalsConnection(kXBAR1_InputIomuxXbarInout08, kXBAR1_OutputEqdc2Phasea) != kStatus_Success ||
        XBAR_SetSignalsConnection(kXBAR1_InputIomuxXbarInout09, kXBAR1_OutputEqdc2Phaseb) != kStatus_Success) {
        return false;
    }

    eqdc_config_t config;
    EQDC_GetDefaultConfig(&config);
    config.countMode = kEQDC_QuadratureX4;
    config.filterPhaseA = true;
    config.filterPhaseB = true;
    config.filterSamplePeriod = 31u;
    for (unsigned wheel = 0; wheel < WHEEL_COUNT; ++wheel) {
        EQDC_Type *const counter = counters[wheel];
        EQDC_Init(counter, &config);
        EQDC_DoSoftwareLoadInitialPositionValue(counter);
        EQDC_ClearStatusFlags(counter, kEQDC_SimultPhaseChangeFlag);
    }
    return true;
}

WheelEncoders rt1186_encoders_sample(uint32_t time_ms, uint32_t *phase_error_mask)
{
    WheelEncoders sample = {.time_ms = time_ms};
    uint32_t errors = 0u;
    for (unsigned wheel = 0; wheel < WHEEL_COUNT; ++wheel) {
        EQDC_Type *const counter = counters[wheel];
        sample.counts[wheel] = EQDC_GetPosition(counter);
        if ((EQDC_GetStatusFlags(counter) & kEQDC_SimultPhaseChangeFlag) != 0u) {
            errors |= 1u << wheel;
            EQDC_ClearStatusFlags(counter, kEQDC_SimultPhaseChangeFlag);
        }
    }
    *phase_error_mask = errors;
    sample.valid = errors == 0u;
    return sample;
}
