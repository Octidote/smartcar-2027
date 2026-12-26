#include "mcxa153_capture.h"
#ifdef HEAD_BENCH_PROFILE
#include "snapshot_profile.h"
#if !defined(HEAD_BENCH_DUAL_SNAPSHOT) || !defined(HEAD_BENCH_DIRECT_3V3) || defined(SI24_BENCH_CHANNEL)
#error "Profiler requires an isolated, stopped dual snapshot"
#endif
volatile SnapshotProfile head_profile;
#endif

#include "fsl_clock.h"
#include "fsl_ctimer.h"
#include "fsl_edma.h"
#include "fsl_inputmux.h"
#include "fsl_lpadc.h"
#include "fsl_port.h"
#ifdef HEAD_BENCH_PROFILE
static uint32_t profile_time(void) { return CTIMER2->TC; }
#endif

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
#ifdef HEAD_BENCH_150K
_Static_assert(RING_BYTES == 1920, "DMA major loop must cover two 200 us halves");
#else
_Static_assert(RING_BYTES == 2048, "DMA destination modulo must match the ring size");
#endif
_Static_assert(ADC_CMDH_COUNT == 7, "Use the MCXA153 ADC device headers");
_Static_assert(BATTERY_TRIGGER < ADC_TCTRL_COUNT, "Battery software trigger is unavailable");
_Static_assert(ADC_RESFIFO_CMDSRC_MASK == UINT32_C(0x07000000), "FIFO command tag differs");
_Static_assert(ADC_RESFIFO_LOOPCNT_MASK == UINT32_C(0x00f00000), "FIFO loop tag differs");
_Static_assert(ADC_RESFIFO_TSRC_MASK == UINT32_C(0x00030000), "FIFO trigger tag differs");

#ifdef HEAD_BENCH_150K
static _Alignas(32) volatile uint32_t ring[RING_WORDS];
#else
static _Alignas(RING_BYTES) volatile uint32_t ring[RING_WORDS];
#endif
static uint32_t transfer_copy[BEACON_DMA_WORDS];
static BeaconAcquisition acquisition;
static volatile uint32_t published;
static volatile uint32_t last_interrupt;
#ifdef HEAD_BENCH_QUEUED
#if defined(HEAD_BENCH_SNAPSHOT) || !defined(HEAD_BENCH_DIRECT_3V3) || \
    (defined(SI24_BENCH_CHANNEL) && (!defined(RADIO_NRF24L01) || defined(HEAD_BENCH_150K)))
#error "Queue experiment requires the isolated UART or NRF1 160k fixture"
#endif
enum { QUEUE_DEPTH = 8 };
typedef struct {
    uint32_t words[BEACON_DMA_WORDS];
    uint32_t end_cycles, end_ticks;
} CapturedChunk;
static CapturedChunk pending[QUEUE_DEPTH];
static volatile uint32_t consumed;
static bool dma_owns_slot(unsigned slot);
/* Cumulative over restarts. Each timer tick represents 1/12 microsecond. */
volatile struct {
    uint32_t max_depth, max_copy_ticks, max_chunk_ticks, max_window_lag_ticks;
    uint32_t full, copy_errors, stale;
} queue_stats;
#else
static volatile uint32_t last_dma_end_cycles;
#endif
static volatile bool dma_fault;
#ifndef HEAD_BENCH_QUEUED
static uint32_t consumed;
#endif
static bool running;
static bool initialized;

#ifdef HEAD_BENCH_SNAPSHOT
#ifdef HEAD_BENCH_DUAL_SNAPSHOT
enum { CONFIRM_HZ = 150000, CONFIRM_SCANS = 288, CONFIRM_TICKS = TIMER_HZ / CONFIRM_HZ };
_Static_assert(TIMER_HZ % CONFIRM_HZ == 0 && CONFIRM_SCANS % BEACON_DMA_SCANS == 0,
               "Confirmation must use whole timer ticks and DMA transfers");
static volatile bool confirming;
static uint32_t first_end_ticks;
#endif
/* A one-shot SWD record. The first word is the commit marker, set only
 * after the last half-buffer and its hardware status have been checked. */
#ifndef HEAD_BENCH_PROFILE
volatile
#endif
struct {
    uint32_t ready, rate, scans, channels;
#ifdef HEAD_BENCH_DUAL_SNAPSHOT
    uint32_t confirm_rate, confirm_scans, gap_ticks, timer_hz;
#ifdef HEAD_BENCH_PROFILE
    uint16_t adc[(BEACON_SAMPLES + CONFIRM_SCANS) * BEACON_CHANNELS];
#else
    uint16_t adc[BEACON_SAMPLES + CONFIRM_SCANS][BEACON_CHANNELS];
#endif
#else
    uint16_t adc[BEACON_SAMPLES][BEACON_CHANNELS];
#endif
} head_snapshot;
#ifdef HEAD_BENCH_DUAL_SNAPSHOT
_Static_assert(sizeof head_snapshot == 14880, "Update paired snapshot format");
#else
_Static_assert(sizeof head_snapshot == 10256, "Update snapshot file format");
#endif

static BeaconCaptureStatus copy_snapshot(uint32_t chunk)
{
    unsigned scans = BEACON_SAMPLES, offset = 0;
#ifdef HEAD_BENCH_DUAL_SNAPSHOT
    if (confirming) {
        scans = CONFIRM_SCANS;
        offset = BEACON_SAMPLES;
    }
#endif
    if (chunk >= scans / BEACON_DMA_SCANS) return BEACON_WINDOW_DISCARDED;
    for (unsigned i = 0; i < BEACON_DMA_WORDS; ++i) {
        const unsigned ch = i % BEACON_CHANNELS;
        const uint32_t expected = ch == 7u ? 0x82000000u : 0x81000000u | (ch << 20);
        const uint32_t sample = transfer_copy[i];
        if ((sample & 0x87f38000u) != expected) return BEACON_WINDOW_DISCARDED;
#ifdef HEAD_BENCH_PROFILE
        head_snapshot.adc[offset * BEACON_CHANNELS + chunk * BEACON_DMA_WORDS + i] =
#else
        head_snapshot.adc[offset + chunk * BEACON_DMA_SCANS + i / BEACON_CHANNELS][ch] =
#endif
            (uint16_t)((sample >> 3) & BEACON_ADC_MAX);
    }
    return chunk + 1u == scans / BEACON_DMA_SCANS ? BEACON_WINDOW_READY : BEACON_ACQUIRING;
}
#endif

#include "mcxa153_adc_setup.h"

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

#ifdef HEAD_BENCH_QUEUED
static bool enqueue_half(uint32_t now, uint32_t end_cycles)
{
    const uint32_t sequence = published;
    const uint32_t depth = sequence - consumed;
    if (depth >= QUEUE_DEPTH) {
        ++queue_stats.full;
        return false;
    }
    const unsigned slot = sequence & 1u;
    CapturedChunk *dst = &pending[sequence % QUEUE_DEPTH];
    if (dma_owns_slot(slot)) {
        ++queue_stats.copy_errors;
        return false;
    }
    __DMB();
    for (unsigned i = 0; i < BEACON_DMA_WORDS; ++i)
        dst->words[i] = ring[slot * BEACON_DMA_WORDS + i];
    __DMB();
    const uint32_t elapsed = CTIMER2->TC - now;
    if (elapsed > queue_stats.max_copy_ticks) queue_stats.max_copy_ticks = elapsed;
    if (elapsed >= CHUNK_TICKS || dma_owns_slot(slot) || adc_lost_samples()) {
        ++queue_stats.copy_errors;
        return false;
    }
    dst->end_cycles = end_cycles;
    dst->end_ticks = now;
    if (depth + 1u > queue_stats.max_depth) queue_stats.max_depth = depth + 1u;
    return true;
}
#endif

void DMA_CH0_IRQHandler(void)
{
    const uint32_t end_cycles = SysTick->VAL;
    const uint32_t flags = EDMA_GetChannelStatusFlags(DMA0, DMA_CHANNEL);
    const uint32_t now = CTIMER2->TC;
    const uint32_t elapsed = now - last_interrupt;
    const uint32_t interval =
#ifdef HEAD_BENCH_DUAL_SNAPSHOT
        confirming ? CONFIRM_TICKS * BEACON_DMA_SCANS :
#endif
        CHUNK_TICKS;
    if ((flags & kEDMA_ErrorFlag) != 0u || adc_lost_samples() ||
        (published != 0u && (elapsed < interval - SCAN_TICKS / 2u ||
                             elapsed > interval + SCAN_TICKS / 2u))
#ifdef HEAD_BENCH_QUEUED
        || ((flags & kEDMA_InterruptFlag) != 0u && !enqueue_half(now, end_cycles))
#endif
        ) {
        CTIMER_StopTimer(CTIMER0);
        EDMA_DisableChannelRequest(DMA0, DMA_CHANNEL);
        dma_fault = true;
    } else if ((flags & kEDMA_InterruptFlag) != 0u) {
#ifdef HEAD_BENCH_DUAL_SNAPSHOT
        if (confirming && published == 0u) {
            /* Approximate gap using DMA end stamps, not a sampled analog edge. */
            head_snapshot.gap_ticks = now - first_end_ticks - interval;
        }
#endif
        last_interrupt = now;
#ifndef HEAD_BENCH_QUEUED
        last_dma_end_cycles = end_cycles;
#endif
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
#ifdef HEAD_BENCH_DUAL_SNAPSHOT
    if (confirming) {
        if (CTIMER_SetupPwmPeriod(CTIMER0, kCTIMER_Match_3, kCTIMER_Match_0,
                                 CONFIRM_TICKS - 1u, CONFIRM_TICKS / 2u, false) != kStatus_Success) return false;
    }
#endif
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
#ifdef HEAD_BENCH_150K
    /* 480 words: rewind DADDR on major completion, not at a 2 KiB boundary. */
    transfer.dstAddrModulo = kEDMA_ModuloDisable;
    transfer.dstMajorLoopOffset = -(int32_t)RING_BYTES;
#else
    transfer.dstAddrModulo = kEDMA_Modulo2Kbytes;
#endif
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
#ifdef HEAD_BENCH_QUEUED
    const uint32_t start = CTIMER2->TC;
    const uint32_t sequence = consumed;
    if (dma_fault || adc_lost_samples() || start - interrupt_time > 2u * CHUNK_TICKS ||
        available - sequence > QUEUE_DEPTH) {
        mcxa153_capture_stop();
        return BEACON_WINDOW_DISCARDED;
    }
    if (available == sequence) return BEACON_ACQUIRING;
    __DMB();
    const CapturedChunk *src = &pending[sequence % QUEUE_DEPTH];
    const uint32_t end_cycles = src->end_cycles;
    const uint32_t end_ticks = src->end_ticks;
    const BeaconCaptureStatus result = beacon_acquire(&acquisition, src->words, sequence, false,
                                                      calibration, observation, diagnostics);
    /* Release only after the last read. A full IRQ queue during reduction is
     * a capture fault, even if the just-completed window looks plausible. */
    __DMB();
    consumed = sequence + 1u;
    const uint32_t latest = last_interrupt;
    const uint32_t finish = CTIMER2->TC;
    const uint32_t lag = finish - end_ticks;
    if (finish - start > queue_stats.max_chunk_ticks) queue_stats.max_chunk_ticks = finish - start;
    if (result == BEACON_WINDOW_READY && lag > queue_stats.max_window_lag_ticks)
        queue_stats.max_window_lag_ticks = lag;
    if (lag >= QUEUE_DEPTH * CHUNK_TICKS || finish - latest > 2u * CHUNK_TICKS) {
        ++queue_stats.stale;
        dma_fault = true;
    }
#else
    const uint32_t end_cycles = last_dma_end_cycles;
    const uint32_t current_time = CTIMER2->TC;
    const uint32_t timeout =
#ifdef HEAD_BENCH_DUAL_SNAPSHOT
        confirming ? 2u * BEACON_DMA_SCANS * CONFIRM_TICKS :
#endif
        2u * CHUNK_TICKS;
    if (dma_fault || adc_lost_samples() || current_time - interrupt_time > timeout || available - consumed > 1u) {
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

#ifdef HEAD_BENCH_SNAPSHOT
    (void)calibration;
    (void)diagnostics;
    const BeaconCaptureStatus result = copy_snapshot(consumed++);
#else
    const BeaconCaptureStatus result = beacon_acquire(&acquisition, transfer_copy, consumed++, false,
                                                      calibration, observation, diagnostics);
#endif
#endif
    if (result == BEACON_WINDOW_DISCARDED || dma_fault || adc_lost_samples()) {
        *observation = (BeaconObservation){0};
        mcxa153_capture_stop();
        return BEACON_WINDOW_DISCARDED;
    }
    if (result == BEACON_WINDOW_READY && window_end_cycles != NULL) {
        *window_end_cycles = end_cycles;
    }
#ifdef HEAD_BENCH_SNAPSHOT
    if (result == BEACON_WINDOW_READY) {
        mcxa153_capture_stop();
        if (dma_fault || adc_lost_samples()) return BEACON_WINDOW_DISCARDED;
#ifdef HEAD_BENCH_DUAL_SNAPSHOT
        if (!confirming) {
            first_end_ticks = interrupt_time;
            confirming = true;
            return mcxa153_capture_start() ? BEACON_ACQUIRING : BEACON_WINDOW_DISCARDED;
        }
        if (head_snapshot.gap_ticks > TIMER_HZ / 1000u) return BEACON_WINDOW_DISCARDED;
        head_snapshot.confirm_rate = CONFIRM_HZ;
        head_snapshot.confirm_scans = CONFIRM_SCANS;
        head_snapshot.timer_hz = TIMER_HZ;
#endif
        head_snapshot.rate = BEACON_SAMPLE_HZ;
        head_snapshot.scans = BEACON_SAMPLES;
        head_snapshot.channels = BEACON_CHANNELS;
        __DMB();
#ifdef HEAD_BENCH_DUAL_SNAPSHOT
        head_snapshot.ready = 0x32574152u; /* RAW2 */
#ifdef HEAD_BENCH_PROFILE
        SnapshotProfile completed;
        if (!profile_snapshot(head_snapshot.adc, calibration, profile_time, &completed))
            return BEACON_WINDOW_DISCARDED;
        head_profile = completed;
        __DMB();
        head_profile.ready = 0x31465250u; /* PRF1 */
#endif
#else
        head_snapshot.ready = 0x31574152u; /* RAW1, little endian */
#endif
    }
#endif
    return result;
}
