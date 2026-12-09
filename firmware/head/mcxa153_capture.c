#include "mcxa153_capture.h"

#include "fsl_clock.h"
#include "fsl_ctimer.h"
#include "fsl_edma.h"
#include "fsl_inputmux.h"
#include "fsl_lpadc.h"
#include "fsl_port.h"

enum {
    DMA_CHANNEL = 0,
    ADC_TRIGGER = 0,
    BATTERY_TRIGGER = 1,
    BATTERY_COMMAND = 3,
    BATTERY_CHANNEL = 8,
    TIMER_HZ = 12000000,
    ADC_HZ = 48000000,
    CALIBRATION_TIMEOUT_TICKS = TIMER_HZ / 100,
    BATTERY_TIMEOUT_TICKS = TIMER_HZ / 10000,
    SCAN_TICKS = TIMER_HZ / BEACON_SAMPLE_HZ,
    CHUNK_TICKS = BEACON_DMA_SCANS * SCAN_TICKS,
    RING_WORDS = 2 * BEACON_DMA_WORDS,
    RING_BYTES = RING_WORDS * sizeof(uint32_t),
};

_Static_assert(TIMER_HZ % BEACON_SAMPLE_HZ == 0, "Timer must divide the ADC trigger rate exactly");
_Static_assert(RING_BYTES == 2048, "DMA destination modulo must match the ring size");
_Static_assert(ADC_CMDH_COUNT == 7, "Use the MCXA153 ADC device headers");
_Static_assert(BATTERY_TRIGGER < ADC_TCTRL_COUNT, "Battery software trigger is unavailable");
_Static_assert(ADC_RESFIFO_CMDSRC_MASK == UINT32_C(0x07000000), "FIFO command tag differs");
_Static_assert(ADC_RESFIFO_LOOPCNT_MASK == UINT32_C(0x00f00000), "FIFO loop tag differs");
_Static_assert(ADC_RESFIFO_TSRC_MASK == UINT32_C(0x00030000), "FIFO trigger tag differs");

static _Alignas(RING_BYTES) volatile uint32_t ring[RING_WORDS];
static uint32_t transfer_copy[BEACON_DMA_WORDS];
static BeaconAcquisition acquisition;
static volatile uint32_t published;
static volatile uint32_t last_interrupt;
static volatile uint32_t last_dma_end_cycles;
static volatile bool dma_fault;
static uint32_t consumed;
static bool running;
static bool initialized;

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
    INPUTMUX_AttachSignal(INPUTMUX0, ADC_TRIGGER, kINPUTMUX_Ctimer0M0ToAdc0Trigger);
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
    if (CTIMER_SetupPwmPeriod(CTIMER0, kCTIMER_Match_3, kCTIMER_Match_0,
                             SCAN_TICKS - 1u, SCAN_TICKS / 2u, false) != kStatus_Success) {
        return false;
    }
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

static bool ensure_initialized(void)
{
    if (!initialized) {
        initialized = initialize_peripherals();
    }
    return initialized;
}

bool mcxa153_capture_read_battery(uint16_t *adc_counts)
{
    if (running || !ensure_initialized() ||
        !wait_adc_flag(&ADC0->STAT, ADC_STAT_ADC_ACTIVE_MASK, false, BATTERY_TIMEOUT_TICKS)) {
        return false;
    }
    /* The timer and DMA are stopped. Discard any tail from the optical scan. */
    LPADC_DoResetFIFO(ADC0);
    LPADC_ClearStatusFlags(ADC0, kLPADC_ResultFIFO0OverflowFlag);
    LPADC_ClearTriggerStatusFlags(ADC0, kLPADC_Trigger1InterruptedFlag | kLPADC_Trigger1CompletedFlag);
    LPADC_DoSoftwareTrigger(ADC0, 1u << BATTERY_TRIGGER);

    lpadc_conv_result_t result;
    if (!wait_adc_flag(&ADC0->FCTRL, ADC_FCTRL_FCOUNT_MASK, true, BATTERY_TIMEOUT_TICKS) ||
        !LPADC_GetConvResult(ADC0, &result) ||
        result.commandIdSource != BATTERY_COMMAND || result.triggerIdSource != BATTERY_TRIGGER ||
        result.loopCountIndex != 0u || (result.convValue & UINT16_C(0x8000)) != 0u ||
        !wait_adc_flag(&ADC0->STAT, ADC_STAT_ADC_ACTIVE_MASK, false, BATTERY_TIMEOUT_TICKS)) {
        return false;
    }
    *adc_counts = (uint16_t)(result.convValue >> 3);
    return true;
}

static bool adc_lost_samples(void)
{
    return (LPADC_GetStatusFlags(ADC0) & kLPADC_ResultFIFO0OverflowFlag) != 0u ||
           (LPADC_GetTriggerStatusFlags(ADC0) & kLPADC_Trigger0InterruptedFlag) != 0u;
}

void DMA_CH0_IRQHandler(void)
{
    const uint32_t end_cycles = SysTick->VAL;
    const uint32_t flags = EDMA_GetChannelStatusFlags(DMA0, DMA_CHANNEL);
    const uint32_t now = CTIMER2->TC;
    const uint32_t elapsed = now - last_interrupt;
    if ((flags & kEDMA_ErrorFlag) != 0u || adc_lost_samples() ||
        (published != 0u && (elapsed < CHUNK_TICKS - SCAN_TICKS / 2u ||
                             elapsed > CHUNK_TICKS + SCAN_TICKS / 2u))) {
        CTIMER_StopTimer(CTIMER0);
        EDMA_DisableChannelRequest(DMA0, DMA_CHANNEL);
        dma_fault = true;
    } else if ((flags & kEDMA_InterruptFlag) != 0u) {
        last_interrupt = now;
        last_dma_end_cycles = end_cycles;
        __DMB();
        ++published;
    }
    EDMA_ClearChannelStatusFlags(DMA0, DMA_CHANNEL,
                                 flags & (kEDMA_ErrorFlag | kEDMA_InterruptFlag));
    SDK_ISR_EXIT_BARRIER;
}

bool mcxa153_capture_start(void)
{
    if (running) {
        return false;
    }
    if (!ensure_initialized()) {
        return false;
    }
    if (!wait_adc_flag(&ADC0->STAT, ADC_STAT_ADC_ACTIVE_MASK, false, BATTERY_TIMEOUT_TICKS)) {
        return false;
    }
    acquisition = (BeaconAcquisition){0};
    published = 0;
    consumed = 0;
    dma_fault = false;

    LPADC_DoResetFIFO(ADC0);
    LPADC_ClearStatusFlags(ADC0, kLPADC_ResultFIFO0OverflowFlag);
    LPADC_ClearTriggerStatusFlags(ADC0, kLPADC_Trigger0InterruptedFlag | kLPADC_Trigger0CompletedFlag);
    EDMA_ResetChannel(DMA0, DMA_CHANNEL);
    edma_transfer_config_t transfer;
    EDMA_PrepareTransfer(&transfer, (void *)&ADC0->RESFIFO, sizeof(uint32_t), (void *)ring,
                         sizeof(uint32_t), sizeof(uint32_t), RING_BYTES, kEDMA_PeripheralToMemory);
    transfer.dstAddrModulo = kEDMA_Modulo2Kbytes;
    EDMA_SetTransferConfig(DMA0, DMA_CHANNEL, &transfer, NULL);
    EDMA_SetChannelMux(DMA0, DMA_CHANNEL, kDma0RequestMuxAdc0FifoRequest);
    EDMA_EnableAutoStopRequest(DMA0, DMA_CHANNEL, false);
    EDMA_EnableChannelInterrupts(DMA0, DMA_CHANNEL,
                                 kEDMA_HalfInterruptEnable | kEDMA_MajorInterruptEnable | kEDMA_ErrorInterruptEnable);
    LPADC_EnableFIFOWatermarkDMA(ADC0, true);
    NVIC_ClearPendingIRQ(DMA_CH0_IRQn);
    NVIC_SetPriority(DMA_CH0_IRQn, 1u);
    (void)EnableIRQ(DMA_CH0_IRQn);
    EDMA_EnableChannelRequest(DMA0, DMA_CHANNEL);
    CTIMER_Reset(CTIMER0);
    last_interrupt = CTIMER2->TC;
    running = true;
    CTIMER_StartTimer(CTIMER0);
    return true;
}

void mcxa153_capture_stop(void)
{
    if (running) {
        CTIMER_StopTimer(CTIMER0);
        EDMA_DisableChannelRequest(DMA0, DMA_CHANNEL);
        LPADC_EnableFIFOWatermarkDMA(ADC0, false);
        (void)DisableIRQ(DMA_CH0_IRQn);
        running = false;
    }
}

static bool dma_owns_slot(unsigned slot)
{
    const uintptr_t destination = EDMA_TCD_DADDR(EDMA_TCD_BASE(DMA0, DMA_CHANNEL), EDMA_TCD_TYPE(DMA0));
    const uintptr_t beginning = (uintptr_t)ring;
    if (destination < beginning || destination >= beginning + RING_BYTES) {
        return true;
    }
    return slot == (destination - beginning) / sizeof transfer_copy;
}

BeaconCaptureStatus mcxa153_capture_poll(const BeaconCalibration *calibration,
                                         BeaconObservation *observation, BeaconDiagnostics *diagnostics,
                                         uint32_t *window_end_cycles)
{
    *observation = (BeaconObservation){0};
    if (!running) {
        return BEACON_WINDOW_DISCARDED;
    }
    const uint32_t available = published;
    const uint32_t interrupt_time = last_interrupt;
    const uint32_t end_cycles = last_dma_end_cycles;
    const uint32_t current_time = CTIMER2->TC;
    if (dma_fault || adc_lost_samples() || current_time - interrupt_time > 2u * CHUNK_TICKS || available - consumed > 1u) {
        mcxa153_capture_stop();
        return BEACON_WINDOW_DISCARDED;
    }
    if (available == consumed) {
        return BEACON_ACQUIRING;
    }

    const unsigned slot = consumed & 1u;
    __DMB();
    if (dma_owns_slot(slot)) {
        mcxa153_capture_stop();
        return BEACON_WINDOW_DISCARDED;
    }
    for (unsigned i = 0; i < BEACON_DMA_WORDS; ++i) {
        transfer_copy[i] = ring[slot * BEACON_DMA_WORDS + i];
    }
    __DMB();
    if (dma_fault || adc_lost_samples() || dma_owns_slot(slot) || available != published) {
        mcxa153_capture_stop();
        return BEACON_WINDOW_DISCARDED;
    }

    const BeaconCaptureStatus result = beacon_acquire(&acquisition, transfer_copy, consumed++, false,
                                                      calibration, observation, diagnostics);
    if (result == BEACON_WINDOW_DISCARDED || dma_fault || adc_lost_samples()) {
        *observation = (BeaconObservation){0};
        mcxa153_capture_stop();
        return BEACON_WINDOW_DISCARDED;
    }
    if (result == BEACON_WINDOW_READY && window_end_cycles != NULL) {
        *window_end_cycles = end_cycles;
    }
    return result;
}
