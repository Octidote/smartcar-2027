/* SWC1 stationary continuity test, MCXA153VLH. No battery or motor.
 * SRF1 adds wireless. CLK1 routes the acquisition timer to J202-7 for a probe.
 * Both have distinct build flags and SWD tags. Never combine these fixtures.
 * SWF1 is a separate measured-clock build. All other variants keep SWP1 weights.
 * Separate translation unit: do not relink it into an existing bench image. */
#include "beacon_150k.c"
#ifdef SWEEP_MEASURED_CLOCK
#if defined(SWEEP_RADIO_FIXTURE) || defined(SWEEP_CLOCK_PROBE)
#error "A measured-clock test does not drive J202-7 or a radio"
#endif
#include "sweep_measured.h"
#else
#include "sweep_weights.h"
#endif
#include "fsl_clock.h"
#include "fsl_ctimer.h"
#include "fsl_edma.h"
#include "fsl_inputmux.h"
#include "fsl_lpadc.h"
#include "fsl_port.h"
#include "fsl_spc.h"

#if !defined(HEAD_SWEEP_CONTINUITY) || !defined(HEAD_BENCH_DIRECT_3V3) || \
    !defined(HEAD_BENCH_150K) || !defined(TEST_STREAM_COHERENT) || \
    defined(HEAD_BENCH_SNAPSHOT) || \
    defined(HEAD_BENCH_SWEEP_SNAPSHOT) || defined(HEAD_BENCH_COHERENT)
#error "Build this 3.3 V capture fixture separately"
#endif
#if defined(SWEEP_CLOCK_PROBE) && defined(SWEEP_RADIO_FIXTURE)
#error "Use CLK1 on the isolated bench only"
#endif
#if !defined(SWEEP_RADIO_FIXTURE) && (defined(SI24_BENCH_CHANNEL) || defined(RADIO_NRF24L01))
#error "No radio in the isolated SWC1 build"
#endif

enum {
    CORE_HZ = 96000000, TIMER_HZ = 12000000, ADC_HZ = 48000000,
    ADC_TRIGGER = 0, BATTERY_TRIGGER = 1, BATTERY_COMMAND = 3, BATTERY_CHANNEL = 8,
    CALIBRATION_TIMEOUT_TICKS = TIMER_HZ / 100,
    ADC_DATA = 0, PERIOD = 1, EDGES = 2, TRIGGER_MATCH = 12, COPY_MATCH = 40,
    HALF = 75, WORDS = HALF*8, HALF_TICKS = 6000, PARTS = 8, BATCH = 250, DEPTH = 3,
    TOTAL = BATCH*PARTS,
#ifdef SWEEP_RADIO_FIXTURE
    SWC_OK = 0x31435253, SWC_ERROR = 0x45435253,
#elif defined(SWEEP_CLOCK_PROBE)
    SWC_OK = 0x314b4c43, SWC_ERROR = 0x454b4c43,
#elif defined(SWEEP_MEASURED_CLOCK)
    SWC_OK = 0x31465753, SWC_ERROR = 0x45465753,
#else
    SWC_OK = 0x31435753, SWC_ERROR = 0x45435753,
#endif
    CLIPPED = 1, INTERFERENCE = 2, DETECTED = 4
};
enum Failure {
    NONE, CLOCK_ERROR, CONFIG_ERROR, DMA_ERROR, ADC_ERROR, WRONG_HALF, QUEUE_FULL,
    IRQ_TIME, STALE, BAD_TRIGGER, BAD_TAG, LATE_RESULT, INCOMPLETE, MANUAL
};
#include "mcxa153_clock.h"
/* Reuse the reviewed SWP1 M1-to-ADC0 / M1-to-capture routing only. */
#define HEAD_BENCH_SWEEP_SNAPSHOT
#include "mcxa153_adc_setup.h"
#undef HEAD_BENCH_SWEEP_SNAPSHOT

typedef struct {
    uint32_t last_edge;
    uint16_t delay_ticks;
    uint8_t flags, depth;
    float bearing, peak, directionality;
} Window;
typedef struct {
    uint32_t tag, version, error, error_index, start, first, last, end;
    uint32_t produced, processed, windows, hits, clipped, interference, high_water, max_copy;
    uint32_t max_age, max_process, max_delay, weights_crc, adc_flags, trigger_flags, dma_flags, crc;
    Window record[BATCH];
} Capture;
typedef struct {
    uint32_t raw[WORDS], stamp[HALF];
    uint32_t arrived, depth;
} Block;

_Static_assert(sizeof(Window) == 20 && sizeof(Capture) == 5096 && offsetof(Capture,crc) == 92, "SWC1 ABI");
_Static_assert(BEACON_CHANNELS == 8 && BEACON_SAMPLES == HALF*PARTS && BEACON_BLOCK_SAMPLES == HALF*2,
               "Detector dimensions");
_Static_assert(FSL_FEATURE_EDMA_INSTANCE_CHANNELn(DMA0) >= 3, "Three DMA channels required");

volatile Capture stream_dump;
volatile uint32_t stream_stop;
static _Alignas(32) volatile uint32_t raw[2][WORDS];
static _Alignas(32) volatile uint32_t stamps[2][HALF];
static uint32_t periods[HALF];
static Block pending[DEPTH];
static volatile uint32_t published, consumed, irq_error, last_irq;
static volatile bool running;
static int32_t partial[8][8];
static BeaconAcquisition window;
static uint32_t previous_edge, depth_peak;
static const BeaconCalibration cal = {.channels={
    {0.0f,1}, {.7853981633974483f,1}, {1.5707963267948966f,1}, {2.356194490192345f,1},
    {3.141592653589793f,1}, {3.9269908169872414f,1}, {4.71238898038469f,1}, {5.497787143782138f,1}
}};

static uint32_t checksum(const volatile void *data, size_t size)
{
    uint32_t crc = UINT32_MAX;
    const volatile uint8_t *p = data;
    while (size--) {
        crc ^= *p++;
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (crc >> 1u) ^ ((crc & 1u) ? 0xedb88320u : 0u);
    }
    return ~crc;
}

#ifdef SWEEP_RADIO_FIXTURE
#include "sweep_radio.h"
#endif

static uint32_t spacing(unsigned j)
{
    return j < 37u ? 82u : j == 37u ? 80u : 78u;
}

static void descriptor(unsigned channel, volatile const void *src, volatile void *dst, unsigned bytes,
                       edma_transfer_type_t kind, int32_t mux)
{
    EDMA_ResetChannel(DMA0,channel);
    edma_transfer_config_t t;
    EDMA_PrepareTransfer(&t,(void *)src,4u,(void *)dst,4u,4u,bytes,kind);
    t.enabledInterruptMask = 0u;
    if (channel == PERIOD) t.srcMajorLoopOffset = -(int32_t)bytes;
    else t.dstMajorLoopOffset = -(int32_t)bytes;
    EDMA_SetTransferConfig(DMA0,channel,&t,NULL);
    EDMA_SetChannelMux(DMA0,channel,mux);
    EDMA_EnableAutoStopRequest(DMA0,channel,false);
}

#ifdef SWEEP_CLOCK_PROBE
/* U200-52 (P0_3) is on the original UART_TX net, J202-7. Expose the
 * same M1 match that clocks the ADC and Timer 2 capture. No GPIO loop.
 * Only a high impedance probe may be attached. No UART / ISP / TDI. */
__attribute__((noinline)) static bool clock_probe_route(void)
{
    CLOCK_EnableClock(kCLOCK_GatePORT0);
    const port_pin_config_t out = {.mux = kPORT_MuxAlt4, .inputBuffer = kPORT_InputBufferDisable};
    PORT_SetPinConfig(PORT0, 3u, &out);
    __DSB();
    return (PORT0->PCR[3] & (PORT_PCR_MUX_MASK | PORT_PCR_IBE_MASK)) == PORT_PCR_MUX(4u);
}
#endif

__attribute__((noinline)) bool stream_arm(void)
{
    CTIMER_StopTimer(CTIMER0);
    CTIMER_Reset(CTIMER0);
    if (CTIMER_SetupPwmPeriod(CTIMER0,kCTIMER_Match_3,kCTIMER_Match_1,
                             spacing(0)-1u,TRIGGER_MATCH,false) != kStatus_Success ||
        CTIMER_SetupPwmPeriod(CTIMER0,kCTIMER_Match_3,kCTIMER_Match_0,
                             spacing(0)-1u,COPY_MATCH,false) != kStatus_Success) return false;
    CTIMER_SetShadowValue(CTIMER0,kCTIMER_Match_3,spacing(0)-1u);
    CTIMER_EnableMatchChannelReload(CTIMER0,kCTIMER_Match_3,true);
    CTIMER_SetupCapture(CTIMER2,kCTIMER_Capture_0,kCTIMER_Capture_RiseEdge,false);
    for (unsigned i=0; i<HALF; ++i) periods[i] = spacing((i+1u)%HALF)-1u;
    LPADC_DoResetFIFO(ADC0);
    LPADC_ClearStatusFlags(ADC0,kLPADC_ResultFIFO0OverflowFlag);
    LPADC_ClearTriggerStatusFlags(ADC0,kLPADC_Trigger0InterruptedFlag | kLPADC_Trigger0CompletedFlag);
    descriptor(ADC_DATA,&ADC0->RESFIFO,raw,sizeof raw,kEDMA_PeripheralToMemory,kDma0RequestMuxAdc0FifoRequest);
    descriptor(PERIOD,periods,&CTIMER0->MSR[3],sizeof periods,kEDMA_MemoryToPeripheral,kDma0RequestMuxCtimer0M1);
    descriptor(EDGES,&CTIMER2->CR[0],stamps,sizeof stamps,kEDMA_PeripheralToMemory,kDma0RequestMuxCtimer0M0);
    EDMA_EnableChannelInterrupts(DMA0,ADC_DATA,kEDMA_HalfInterruptEnable |
                                 kEDMA_MajorInterruptEnable | kEDMA_ErrorInterruptEnable);
    LPADC_EnableFIFOWatermarkDMA(ADC0,true);
    __DMB();
#ifdef SWEEP_CLOCK_PROBE
    if (!clock_probe_route()) return false;
#endif
    for (unsigned ch=0; ch<3; ++ch) EDMA_EnableChannelRequest(DMA0,ch);
    return true;
}

__attribute__((noinline)) void stream_begin(void)
{
    /* Do not create a 5 KiB temporary on the 3 KiB stack. */
    volatile uint8_t *storage=(volatile uint8_t *)&stream_dump;
    for (unsigned i=0; i<sizeof stream_dump; ++i) storage[i]=0u;
    stream_dump.version=1u;
    stream_dump.error_index=UINT32_MAX;
#ifdef SWEEP_MEASURED_CLOCK
    /* Covers the coefficients, rotations, board label and three input pairs. */
    stream_dump.weights_crc=sweep_profile_crc;
#else
    stream_dump.weights_crc=checksum(sweep_weights,sizeof sweep_weights);
#endif
    stream_stop=irq_error=consumed=published=0u;
    previous_edge=depth_peak=0u;
    beacon_prepare_axes(&cal);
    __DMB();
    running=true;
    last_irq=stream_dump.start=CTIMER2->TC;
    CTIMER_StartTimer(CTIMER0);
}

static uint32_t dma_errors(void)
{
    return (EDMA_GetChannelStatusFlags(DMA0,ADC_DATA) | EDMA_GetChannelStatusFlags(DMA0,EDGES) |
            EDMA_GetChannelStatusFlags(DMA0,PERIOD)) & kEDMA_ErrorFlag;
}

static bool adc_errors(void)
{
    return (ADC0->STAT & ADC_STAT_FOF0_MASK) || (ADC0->TSTAT & ADC_TSTAT_TEXC_NUM_MASK);
}

static bool writing(unsigned ch, uintptr_t base, unsigned bytes, unsigned half)
{
    const uintptr_t dst=EDMA_TCD_DADDR(EDMA_TCD_BASE(DMA0,ch),EDMA_TCD_TYPE(DMA0));
    return dst < base || dst >= base+2u*bytes || ((dst-base)&3u) || (dst-base)/bytes == half;
}

static bool unsafe(unsigned half)
{
    return writing(ADC_DATA,(uintptr_t)raw,sizeof raw[0],half) ||
           writing(EDGES,(uintptr_t)stamps,sizeof stamps[0],half);
}

static void stop_requests(void)
{
    CTIMER_StopTimer(CTIMER0);
    for (unsigned ch=0; ch<3; ++ch) EDMA_DisableChannelRequest(DMA0,ch);
    LPADC_EnableFIFOWatermarkDMA(ADC0,false);
    running=false;
    __DSB();
}

/* 75 scans and 600 conversions per half. An application-level queue prevents
 * the next DMA wrap from invalidating partially processed projections. */
static unsigned enqueue(uint32_t now)
{
    const uint32_t n=published, depth=n-consumed;
    const unsigned half=n&1u;
    if (dma_errors()) return DMA_ERROR;
    if (adc_errors()) return ADC_ERROR;
    if (n >= TOTAL || depth >= DEPTH) return QUEUE_FULL;
    const uint32_t dt=now-last_irq;
    if (dt < HALF_TICKS-160u || dt > HALF_TICKS+160u) return IRQ_TIME;
    if (unsafe(half)) return WRONG_HALF;
    /* Stop at the end of the required batch; never count a partial next half. */
    if (n+1u==TOTAL) stop_requests();
    Block *b=&pending[n%DEPTH];
    __DMB();
#pragma GCC unroll 5
    for (unsigned i=0; i<HALF; ++i) b->stamp[i]=stamps[half][i];
#pragma GCC unroll 8
    for (unsigned i=0; i<WORDS; ++i) b->raw[i]=raw[half][i];
    __DMB();
    const uint32_t elapsed=CTIMER2->TC-now;
    if (elapsed >= HALF_TICKS-160u || unsafe(half)) return WRONG_HALF;
    if (dma_errors()) return DMA_ERROR;
    if (adc_errors()) return ADC_ERROR;
    if (elapsed > stream_dump.max_copy) stream_dump.max_copy=elapsed;
    if (depth+1u > stream_dump.high_water) stream_dump.high_water=depth+1u;
    b->arrived=now;
    b->depth=depth+1u;
    last_irq=now;
    __DMB();
    published=n+1u;
    return NONE;
}

void DMA_CH0_IRQHandler(void)
{
    const uint32_t now=CTIMER2->TC;
    const uint32_t flags=EDMA_GetChannelStatusFlags(DMA0,ADC_DATA);
    /* Acknowledge this half before the copy. A later edge must remain
     * pending even if it arrives just before this handler returns. */
    EDMA_ClearChannelStatusFlags(DMA0,ADC_DATA,flags & kEDMA_InterruptFlag);
    if (running) {
        const bool valid=(flags & (kEDMA_InterruptFlag | kEDMA_ErrorFlag))==kEDMA_InterruptFlag;
        const unsigned failure=valid ? enqueue(now) : DMA_ERROR;
        if (failure) {
            irq_error=failure;
            stop_requests();
        }
    }
    if (flags & kEDMA_ErrorFlag) EDMA_ClearChannelStatusFlags(DMA0,ADC_DATA,kEDMA_ErrorFlag);
    SDK_ISR_EXIT_BARRIER;
}

/* Keep the eight independent sums in registers. Tag and rail checks live
 * outside this multiply loop. Each 150-scan column sums to zero, so the
 * 2048 offset cancels exactly before q5. The build verifies each column's
 * absolute sum times 4095 and the separate rotation bounds. */
__attribute__((noinline)) static void accumulate(const uint32_t *restrict raw_words,
    const int16_t (*restrict weights)[8], int32_t *restrict partial_row)
{
    int32_t acc[8];
    memcpy(acc,partial_row,sizeof acc);
    for (unsigned j=0; j<HALF; ++j) {
        const int32_t sample=(int32_t)((raw_words[8*j]>>3)&4095u);
#pragma GCC unroll 8
        for (unsigned k=0; k<8; ++k) acc[k]+=sample*weights[j][k];
    }
    memcpy(partial_row,acc,sizeof acc);
}

#ifdef SWEEP_MEASURED_CLOCK
/* Rephase each pair before q5. Q16 multiply-add in signed 64 bits,
 * round to nearest with ties away from zero as in the independent oracle. */
static int32_t round_q16(int64_t v)
{
    return (int32_t)((v+(v<0 ? -32768 : 32768))/65536);
}

static void align_block(int32_t row[8], unsigned block)
{
    for (unsigned p=0; p<4; ++p) {
        const int32_t x=row[2*p], y=row[2*p+1];
        const int32_t co=sweep_rotation[block][p][0], si=sweep_rotation[block][p][1];
        row[2*p] = round_q16((int64_t)x*co-(int64_t)y*si);
        row[2*p+1] = round_q16((int64_t)y*co+(int64_t)x*si);
    }
}
#endif

/* Project incrementally, in the same sample order as the SWP1 reference.
 * Even after clipping, continue checking every FIFO tag and timestamp. */
static unsigned project_half(const Block *b, unsigned part)
{
    const unsigned block=part/2u, start=(part&1u)*HALF;
    for (unsigned j=0; j<HALF; ++j) {
        const uint32_t stamp=b->stamp[j];
        if (!consumed && !j) {
            const uint32_t first=stamp-stream_dump.start;
            if (first < TRIGGER_MATCH || first >= 78u) return BAD_TRIGGER;
            stream_dump.first=stamp;
        } else if (stamp-previous_edge != spacing((j+HALF-1u)%HALF)) return BAD_TRIGGER;
        previous_edge=stamp;
    }
    if (b->arrived-previous_edge < COPY_MATCH-TRIGGER_MATCH ||
        b->arrived-previous_edge > 200u) return IRQ_TIME;
    uint32_t bad=0;
    unsigned rail=0;
    for (unsigned j=0; j<HALF; ++j) {
#pragma GCC unroll 8
        for (unsigned c=0; c<8; ++c) {
            const uint32_t tag=c==7u ? 0x82000000u : 0x81000000u | (c<<20);
            const uint32_t word=b->raw[8*j+c];
            bad |= (word & 0x87f38000u) ^ tag;
            rail |= (((word>>3)&4095u)-1u) >= 4094u;
        }
    }
    if (bad) return BAD_TAG;
    if (rail) window.clipped=true;
    if (window.clipped) return NONE;
    if (!start) memset(partial,0,sizeof partial);
    for (unsigned c=0; c<8; ++c)
        accumulate(b->raw+c,sweep_weights+start,partial[c]);
    if (start) {
        int64_t carrier=0, harmonic=0, adjacent=0;
        for (unsigned c=0; c<8; ++c) {
#ifdef SWEEP_MEASURED_CLOCK
            align_block(partial[c],block);
#endif
            for (unsigned k=0; k<8; ++k) {
                const int32_t v=q5(partial[c][k]);
                if (k<2) {
                    window.iq[c][block][k]=v;
                    carrier+=sq(v);
                } else {
                    window.harmonics[c][k-2]+=v;
                    if (k<4) harmonic+=sq(v);
                    else adjacent+=sq(v);
                }
            }
        }
        if ((harmonic>sq(108) && 4*harmonic>carrier) || adjacent>16*carrier) window.trigger=true;
    }
    return NONE;
}

__attribute__((noinline)) unsigned stream_poll(void)
{
    if (stream_stop) return MANUAL;
    if (irq_error) return irq_error;
    const uint32_t n=consumed, count=published;
    __DMB();
    const uint32_t start=CTIMER2->TC;
    if (count==n) {
        const uint32_t marker=last_irq;
        /* An IRQ can preempt after the old producer index or time was read. */
        return count==published && CTIMER2->TC-marker>2u*HALF_TICKS ? STALE : NONE;
    }
    if (count < n || count-n > DEPTH || n>=TOTAL) return INCOMPLETE;
    const Block *b=&pending[n%DEPTH];
    const uint32_t age=start-b->arrived;
    if (age>=DEPTH*HALF_TICKS) return STALE;
    if (age>stream_dump.max_age) stream_dump.max_age=age;
    const unsigned part=n%PARTS;
    if (!part) {
        memset(&window,0,sizeof window);
        depth_peak=0;
    }
    if (depth_peak < b->depth) depth_peak=b->depth;
    const unsigned error=project_half(b,part);
    if (error) return error;
    __DMB();
    consumed=n+1u;
    if (part==PARTS-1u) {
        const BeaconObservation obs=decide(&window);
        const uint32_t lag=CTIMER2->TC-previous_edge;
        if (lag>=DEPTH*HALF_TICKS) return LATE_RESULT;
        const uint8_t flags=(uint8_t)((window.clipped ? CLIPPED:0) |
                    (window.trigger ? INTERFERENCE:0) | (obs.detected ? DETECTED:0));
        if (lag>stream_dump.max_delay) stream_dump.max_delay=lag;
        if (window.clipped) ++stream_dump.clipped;
        if (window.trigger) ++stream_dump.interference;
        if (obs.detected) ++stream_dump.hits;
        stream_dump.record[n/PARTS]=(Window){previous_edge,(uint16_t)lag,flags,(uint8_t)depth_peak,
                                             obs.bearing_rad,obs.peak_counts,obs.directionality};
        stream_dump.windows=n/PARTS+1u;
#ifdef SWEEP_RADIO_FIXTURE
        const unsigned tx=sweep_tx_offer(&obs,previous_edge,n/PARTS+1u);
        if (tx) return tx;
#endif
    }
    const uint32_t duration=CTIMER2->TC-start;
    if (duration>stream_dump.max_process) stream_dump.max_process=duration;
    if (duration>=DEPTH*HALF_TICKS) return LATE_RESULT;
    return irq_error;
}

__attribute__((noinline)) void stream_finish(unsigned failure)
{
    if (running) stop_requests();
    __DMB();
    if (!failure && irq_error) failure=irq_error;
    stream_dump.produced=published;
    stream_dump.processed=consumed;
    stream_dump.last=previous_edge;
    if (failure!=CLOCK_ERROR && failure!=CONFIG_ERROR) {
        stream_dump.adc_flags=ADC0->STAT;
        stream_dump.trigger_flags=ADC0->TSTAT;
        stream_dump.dma_flags=dma_errors();
        stream_dump.end=CTIMER2->TC;
        if (!failure && adc_errors()) failure=ADC_ERROR;
        if (!failure && stream_dump.dma_flags) failure=DMA_ERROR;
    }
    if (!failure && (published!=TOTAL || consumed!=TOTAL || stream_dump.windows!=BATCH ||
        previous_edge-stream_dump.first != TOTAL*HALF_TICKS-78u)) failure=INCOMPLETE;
    stream_dump.error=failure;
    stream_dump.error_index=failure ? (irq_error ? published : consumed) : UINT32_MAX;
    if (!failure) stream_dump.crc=checksum(&stream_dump,sizeof stream_dump);
    __DMB();
    stream_dump.tag=failure ? SWC_ERROR : SWC_OK;
    __DSB();
}

int main(void)
{
    stream_dump.tag=0;
#ifdef SWEEP_RADIO_FIXTURE
    sweep_tx_start();
#endif
    unsigned failure=CLOCK_ERROR;
    if (setup_clock()) {
        SysTick->LOAD=SysTick_LOAD_RELOAD_Msk;
        SysTick->VAL=0;
        SysTick->CTRL=SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
        const uint32_t start=SysTick->VAL;
        while (((start-SysTick->VAL)&SysTick_LOAD_RELOAD_Msk) < 120u*(CORE_HZ/1000u)) {}
        failure=CONFIG_ERROR;
        if (initialize_peripherals() && stream_arm()) {
#ifdef SWEEP_RADIO_FIXTURE
            if (!si24_bench_open(&sweep_radio)) {
                failure=RF_INIT;
                goto finish;
            }
#endif
            NVIC_ClearPendingIRQ(DMA_CH0_IRQn);
            NVIC_SetPriority(DMA_CH0_IRQn,1u);
            (void)EnableIRQ(DMA_CH0_IRQn);
            stream_begin();
            uint32_t alive=SysTick->VAL;
            uint32_t seen=0;
            do {
                failure=stream_poll();
#ifdef SWEEP_RADIO_FIXTURE
                if (!failure) failure=sweep_tx_service();
#endif
                if (consumed!=seen) {
                    seen=consumed;
                    alive=SysTick->VAL;
                } else if (((alive-SysTick->VAL)&SysTick_LOAD_RELOAD_Msk)>=CORE_HZ/200u && !failure) {
                    failure=STALE;
                }
            } while (!failure && consumed<TOTAL);
            (void)DisableIRQ(DMA_CH0_IRQn);
#ifdef SWEEP_RADIO_FIXTURE
            if (!failure) failure=sweep_tx_drain();
            sweep_radio.bus.ce(sweep_radio.bus.context,false);
#endif
        }
    }
#ifdef SWEEP_RADIO_FIXTURE
finish:
#endif
    stream_finish(failure);
#ifdef SWEEP_RADIO_FIXTURE
    sweep_tx_commit();
#endif
    for (;;) __WFI();
}
