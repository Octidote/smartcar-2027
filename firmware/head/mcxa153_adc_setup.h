#ifndef HEAD_ADC_SETUP_H
#define HEAD_ADC_SETUP_H

static bool wait_adc_flag(volatile const uint32_t *reg, uint32_t flag, bool set, uint32_t timeout_ticks)
{
    const uint32_t start = CTIMER2->TC;
    while (((*reg & flag) != 0u) != set) {
        if (CTIMER2->TC - start >= timeout_ticks) {
            return false;
        }
    }
    return true;
}

static bool configure_adc(void)
{
    static const uint8_t port2_pins[] = {0, 1, 3, 6, 2, 12, 16};
    const port_pin_config_t analog = {.mux = kPORT_MuxAlt0, .inputBuffer = kPORT_InputBufferDisable};
    CLOCK_EnableClock(kCLOCK_GatePORT1);
    CLOCK_EnableClock(kCLOCK_GatePORT2);
    for (unsigned i = 0; i < sizeof port2_pins; ++i) {
        PORT_SetPinConfig(PORT2, port2_pins[i], &analog);
    }
    PORT_SetPinConfig(PORT1, 11u, &analog);
    PORT_SetPinConfig(PORT1, 10u, &analog);

    lpadc_config_t adc;
    LPADC_GetDefaultConfig(&adc);
    adc.referenceVoltageSource = kLPADC_ReferenceVoltageAlt3;
    adc.powerLevelMode = kLPADC_PowerLevelAlt2;
    adc.enableAnalogPreliminary = true;
    LPADC_Init(ADC0, &adc);
    LPADC_EnableOffsetCalibration(ADC0, true);
    if (!wait_adc_flag(&ADC0->STAT, ADC_STAT_CAL_RDY_MASK, true, CALIBRATION_TIMEOUT_TICKS)) {
        return false;
    }
    LPADC_PrepareAutoCalibration(ADC0);
    if (!wait_adc_flag(&ADC0->GCC[0], ADC_GCC_RDY_MASK, true, CALIBRATION_TIMEOUT_TICKS)) {
        return false;
    }
    LPADC_FinishAutoCalibration(ADC0);

    lpadc_conv_command_config_t command;
    LPADC_GetDefaultConvCommandConfig(&command);
    command.sampleTimeMode = kLPADC_SampleTimeADCK131;
    command.hardwareAverageMode = kLPADC_HardwareAverageCount4;
    command.channelNumber = BATTERY_CHANNEL;
    LPADC_SetConvCommandConfig(ADC0, BATTERY_COMMAND, &command);

    command.sampleTimeMode = kLPADC_SampleTimeADCK11;
    command.hardwareAverageMode = kLPADC_HardwareAverageCount1;
    command.channelNumber = BEACON_ADC_LAST_CHANNEL;
    LPADC_SetConvCommandConfig(ADC0, BEACON_ADC_LAST_COMMAND, &command);
    command.channelNumber = 0;
    command.enableAutoChannelIncrement = true;
    command.loopCount = BEACON_CHANNELS - 2;
    command.chainedNextCommandNumber = BEACON_ADC_LAST_COMMAND;
    LPADC_SetConvCommandConfig(ADC0, BEACON_ADC_FIRST_COMMAND, &command);

    lpadc_conv_trigger_config_t trigger;
    LPADC_GetDefaultConvTriggerConfig(&trigger);
    trigger.targetCommandId = BATTERY_COMMAND;
    LPADC_SetConvTriggerConfig(ADC0, BATTERY_TRIGGER, &trigger);
    trigger.targetCommandId = BEACON_ADC_FIRST_COMMAND;
    trigger.enableHardwareTrigger = true;
    LPADC_SetConvTriggerConfig(ADC0, ADC_TRIGGER, &trigger);
    INPUTMUX_Init(INPUTMUX0);
#ifdef HEAD_BENCH_SWEEP_SNAPSHOT
    INPUTMUX_AttachSignal(INPUTMUX0, ADC_TRIGGER, kINPUTMUX_Ctimer0M1ToAdc0Trigger);
    INPUTMUX_AttachSignal(INPUTMUX0, 0u, kINPUTMUX_Ctimer0M1ToTimer2Captsel);
#else
    INPUTMUX_AttachSignal(INPUTMUX0, ADC_TRIGGER, kINPUTMUX_Ctimer0M0ToAdc0Trigger);
#endif
    INPUTMUX_Deinit(INPUTMUX0);
    return true;
}

static bool initialize_peripherals(void)
{
    const uint32_t fro_hf = CLOCK_GetFreq(kCLOCK_FroHf);
    if (fro_hf < ADC_HZ || fro_hf % ADC_HZ != 0) {
        return false;
    }
    CLOCK_AttachClk(kFRO_HF_to_ADC0);
    CLOCK_SetClockDiv(kCLOCK_DivADC0, fro_hf / ADC_HZ);
    CLOCK_AttachClk(kFRO12M_to_CTIMER0);
    CLOCK_AttachClk(kFRO12M_to_CTIMER2);
    CLOCK_SetClockDiv(kCLOCK_DivCTIMER0, 1u);
    CLOCK_SetClockDiv(kCLOCK_DivCTIMER2, 1u);
    if (CLOCK_GetAdcClkFreq() != ADC_HZ || CLOCK_GetCTimerClkFreq(0u) != TIMER_HZ ||
        CLOCK_GetCTimerClkFreq(2u) != TIMER_HZ) {
        return false;
    }

    ctimer_config_t timer;
    CTIMER_GetDefaultConfig(&timer);
    CTIMER_Init(CTIMER0, &timer);
    CTIMER_Init(CTIMER2, &timer);
#ifndef HEAD_BENCH_SWEEP_SNAPSHOT
    if (CTIMER_SetupPwmPeriod(CTIMER0, kCTIMER_Match_3, kCTIMER_Match_0,
                             SCAN_TICKS - 1u, SCAN_TICKS / 2u, false) != kStatus_Success) {
        return false;
    }
#endif
    CTIMER_StartTimer(CTIMER2);
    if (!configure_adc()) {
        CTIMER_StopTimer(CTIMER2);
        return false;
    }

    edma_config_t dma;
    EDMA_GetDefaultConfig(&dma);
    EDMA_Init(DMA0, &dma);
    return true;
}

#endif
