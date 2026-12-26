/* MCXA153VLH J201 bench only. No UART, wireless, battery, or motor output.
 * The measured events are timer trigger edges, not per-channel aperture times. */
#include "beacon_150k.c"
#include "sweep_weights.h"
#include "fsl_clock.h"
#include "fsl_ctimer.h"
#include "fsl_edma.h"
#include "fsl_inputmux.h"
#include "fsl_lpadc.h"
#include "fsl_port.h"
#include "fsl_spc.h"

#if !defined(HEAD_BENCH_SWEEP_SNAPSHOT) || !defined(HEAD_BENCH_DIRECT_3V3) || \
    !defined(HEAD_BENCH_150K) || !defined(TEST_STREAM_COHERENT) || \
    defined(SI24_BENCH_CHANNEL) || defined(HEAD_BENCH_SNAPSHOT) || defined(RADIO_NRF24L01)
#error "The sweep must run alone on the isolated 3.3 V fixture"
#endif

enum {
    CORE_HZ = 96000000, TIMER_HZ = 12000000, ADC_HZ = 48000000,
    ADC_TRIGGER = 0, BATTERY_TRIGGER = 1, BATTERY_COMMAND = 3, BATTERY_CHANNEL = 8,
    CALIBRATION_TIMEOUT_TICKS = TIMER_HZ / 100,
    SAMPLES = 600, CHANNELS = 8, WORDS = SAMPLES * CHANNELS, PERIODS = 75,
    READ_ADC = 0, SET_PERIOD = 1, READ_STAMP = 2, STOP_TIMER = 3,
    TRIGGER_MATCH = 12, COPY_MATCH = 40, TIMEOUT_TICKS = 60000,
    TAG_OK = 0x31505753, TAG_ERROR = 0x45505753,
};
enum SweepError {
    OK = 0, CLOCK_FAILURE, SETUP_FAILURE, TIMEOUT, DMA_FAILURE, TIMER_RUNNING,
    DMA_COUNT, ADC_FAILURE, STAMP_ERROR, FIFO_TAG, DECODE_TIMEOUT, FIRST_EDGE, DRAIN_ERROR
};

#include "mcxa153_clock.h"
#include "mcxa153_adc_setup.h"

typedef struct {
    uint32_t ready, error, index, timer_hz, core_hz, scans, channels, start;
    uint32_t finish, timer_control, adc_status, adc_triggers, adc_left, adc_words, time_words, period_words;
    uint32_t dma[4];
    uint32_t cycles, clipped, interference, detected;
    float bearing, peak, directionality;
    uint32_t coefficients_check, projection_check, crc, last_edge, stop_writes;
    uint32_t capture_cycles, decode_ticks, timer_before, timer_after;
    uint32_t stamps[SAMPLES];
    uint32_t raw[WORDS];
} SweepDump;

volatile SweepDump sweep_dump;
static uint32_t periods[PERIODS];
static uint32_t stop_word;
_Static_assert(sizeof(SweepDump) == 21744 && offsetof(SweepDump, stamps) == 144 &&
               offsetof(SweepDump, crc) == 116, "Unexpected SWP1 layout");
_Static_assert(FSL_FEATURE_EDMA_INSTANCE_CHANNELn(DMA0) >= 4, "Four transfers required");
_Static_assert(BEACON_CHANNELS == 8 && BEACON_SAMPLES == 600, "Unexpected snapshot geometry");

/* The array is read by eDMA, not a timer ISR. Each write sets the NEXT
 * interval via the MR3 shadow. The 75th transfer rewinds to the first. */
static unsigned interval(unsigned j)
{
    j %= PERIODS;
    return j < 37u ? 82u : j == 37u ? 80u : 78u;
}

static void descriptor(unsigned ch, volatile const void *src, volatile void *dst, unsigned bytes,
                       edma_transfer_type_t kind, int32_t mux)
{
    EDMA_ResetChannel(DMA0, ch);
    edma_transfer_config_t t;
    EDMA_PrepareTransfer(&t, (void *)src, 4u, (void *)dst, 4u, 4u, bytes, kind);
    t.enabledInterruptMask = 0;
    if (ch == SET_PERIOD) t.srcMajorLoopOffset = -(int32_t)sizeof periods;
    EDMA_SetTransferConfig(DMA0, ch, &t, NULL);
    EDMA_SetChannelMux(DMA0, ch, mux);
    EDMA_EnableAutoStopRequest(DMA0, ch, ch != SET_PERIOD);
}

/* Leave the trigger stopped until all four descriptors are armed.
 * M1 feeds the ADC trigger and CTIMER2 capture. M0 copies the latched
 * edge later in the same scan. Copy 600 links a single write of zero to
 * TCR, stopping CTIMER0 while the final ADC conversion is still draining. */
__attribute__((noinline)) bool sweep_arm(void)
{
    CTIMER_StopTimer(CTIMER0);
    CTIMER_Reset(CTIMER0);
    if (CTIMER_SetupPwmPeriod(CTIMER0,kCTIMER_Match_3,kCTIMER_Match_1,
                             interval(0)-1u,TRIGGER_MATCH,false) != kStatus_Success ||
        CTIMER_SetupPwmPeriod(CTIMER0,kCTIMER_Match_3,kCTIMER_Match_0,
                             interval(0)-1u,COPY_MATCH,false) != kStatus_Success) return false;
    CTIMER_SetShadowValue(CTIMER0,kCTIMER_Match_3,interval(0)-1u);
    CTIMER_EnableMatchChannelReload(CTIMER0,kCTIMER_Match_3,true);
    CTIMER_SetupCapture(CTIMER2,kCTIMER_Capture_0,kCTIMER_Capture_RiseEdge,false);
    for (unsigned i=0; i<PERIODS; ++i) periods[i] = interval(i+1u)-1u;
    stop_word = 0u;
    LPADC_DoResetFIFO(ADC0);
    LPADC_ClearStatusFlags(ADC0,kLPADC_ResultFIFO0OverflowFlag);
    LPADC_ClearTriggerStatusFlags(ADC0,kLPADC_Trigger0InterruptedFlag | kLPADC_Trigger0CompletedFlag);
    descriptor(READ_ADC,&ADC0->RESFIFO,sweep_dump.raw,sizeof sweep_dump.raw,
               kEDMA_PeripheralToMemory,kDma0RequestMuxAdc0FifoRequest);
    descriptor(SET_PERIOD,periods,&CTIMER0->MSR[3],sizeof periods,
               kEDMA_MemoryToPeripheral,kDma0RequestMuxCtimer0M1);
    descriptor(READ_STAMP,&CTIMER2->CR[0],sweep_dump.stamps,sizeof sweep_dump.stamps,
               kEDMA_PeripheralToMemory,kDma0RequestMuxCtimer0M0);
    descriptor(STOP_TIMER,&stop_word,&CTIMER0->TCR,sizeof stop_word,kEDMA_MemoryToPeripheral,0u);
    EDMA_SetChannelLink(DMA0,READ_STAMP,kEDMA_MajorLink,STOP_TIMER);
    __DMB();
    LPADC_EnableFIFOWatermarkDMA(ADC0,true);
    for (unsigned ch=0; ch<STOP_TIMER; ++ch) EDMA_EnableChannelRequest(DMA0,ch);
    return true;
}

static uint32_t units(uintptr_t pointer, uintptr_t base, unsigned bytes)
{
    const uintptr_t offset = pointer - base;
    return (offset <= bytes && !(offset & 3u)) ? offset/4u : UINT32_MAX;
}

__attribute__((noinline)) unsigned sweep_capture(void)
{
    volatile SweepDump *r = &sweep_dump;
    const uint32_t start = SysTick->VAL;
    r->timer_before = start;
    r->start = CTIMER2->TC;
    __DSB();
    CTIMER_StartTimer(CTIMER0);
    unsigned error = OK;
    for (;;) {
        const uint32_t adc = EDMA_GetChannelStatusFlags(DMA0,READ_ADC);
        const uint32_t stamp = EDMA_GetChannelStatusFlags(DMA0,READ_STAMP);
        const uint32_t stop = EDMA_GetChannelStatusFlags(DMA0,STOP_TIMER);
        const uint32_t reload = EDMA_GetChannelStatusFlags(DMA0,SET_PERIOD);
        if ((adc|stamp|stop|reload) & kEDMA_ErrorFlag) { error=DMA_FAILURE; break; }
        if ((CTIMER2->TC - r->start) >= TIMEOUT_TICKS ||
            ((start-SysTick->VAL) & SysTick_LOAD_RELOAD_Msk) >= CORE_HZ/200u) {
            error=TIMEOUT;
            break;
        }
        if ((adc & stamp & stop & kEDMA_DoneFlag) != 0u) break;
    }
    r->finish = CTIMER2->TC;
    r->timer_after = SysTick->VAL;
    r->capture_cycles = (start-r->timer_after) & SysTick_LOAD_RELOAD_Msk;
    r->timer_control = CTIMER0->TCR;
    CTIMER_StopTimer(CTIMER0);
    for (unsigned ch=0; ch<4; ++ch) {
        r->dma[ch] = EDMA_GetChannelStatusFlags(DMA0,ch);
        EDMA_DisableChannelRequest(DMA0,ch);
    }
    LPADC_EnableFIFOWatermarkDMA(ADC0,false);
    __DSB();
    r->last_edge = CTIMER2->CR[0];
    r->adc_words = units(EDMA_TCD_DADDR(EDMA_TCD_BASE(DMA0,READ_ADC),EDMA_TCD_TYPE(DMA0)),
                         (uintptr_t)r->raw,sizeof r->raw);
    r->time_words = units(EDMA_TCD_DADDR(EDMA_TCD_BASE(DMA0,READ_STAMP),EDMA_TCD_TYPE(DMA0)),
                          (uintptr_t)r->stamps,sizeof r->stamps);
    r->period_words = units(EDMA_TCD_SADDR(EDMA_TCD_BASE(DMA0,SET_PERIOD),EDMA_TCD_TYPE(DMA0)),
                            (uintptr_t)periods,sizeof periods);
    r->stop_writes = units(EDMA_TCD_SADDR(EDMA_TCD_BASE(DMA0,STOP_TIMER),EDMA_TCD_TYPE(DMA0)),
                           (uintptr_t)&stop_word,sizeof stop_word);
    r->adc_status = ADC0->STAT;
    r->adc_triggers = ADC0->TSTAT;
    r->adc_left = ADC0->FCTRL & ADC_FCTRL_FCOUNT_MASK;
    if (error) return error;
    if (r->timer_control != 0u) return TIMER_RUNNING;
    for (unsigned ch=0; ch<4; ++ch) {
        if ((r->dma[ch] & ~(uint32_t)kEDMA_DoneFlag) ||
            (ch!=SET_PERIOD && r->dma[ch]!=kEDMA_DoneFlag)) return DMA_FAILURE;
    }
    if (r->adc_words!=WORDS || r->time_words!=SAMPLES || r->period_words!=0u ||
        r->stop_writes!=1u) return DMA_COUNT;
    if (r->adc_left || (r->adc_status & (ADC_STAT_FOF0_MASK | ADC_STAT_ADC_ACTIVE_MASK)) ||
        (r->adc_triggers & ADC_TSTAT_TEXC_NUM_MASK)) return ADC_FAILURE;
    /* TCOMP_FLAG depends on a completion interrupt enable. This fixture
     * has no ADC IRQ. The two DADDRs and all result tags prove the counts. */
    const uint32_t nominal = (r->finish-r->start)*8u;
    if (r->capture_cycles>=CORE_HZ/200u || r->capture_cycles*100u<nominal*92u ||
        r->capture_cycles*100u>nominal*108u) return TIMEOUT;
    return OK;
}

/* Simple bitwise CRC-32 for accidental SWD transfer corruption. No
 * checksumming runs while DMA is active. ready and crc are zero in the CRC. */
static uint32_t crc32_bytes(uint32_t crc, const volatile void *data, unsigned n)
{
    const volatile uint8_t *p = data;
    for (unsigned i=0; i<n; ++i) {
        crc ^= p[i];
        for (unsigned bit=0; bit<8; ++bit)
            crc = (crc>>1) ^ ((crc&1u) ? 0xedb88320u : 0u);
    }
    return crc;
}

__attribute__((noinline)) unsigned sweep_validate(void)
{
    volatile SweepDump *r = &sweep_dump;
    const uint32_t first = r->stamps[0] - r->start;
    if (first < TRIGGER_MATCH || first >= 78u) return FIRST_EDGE;
    for (unsigned j=1; j<SAMPLES; ++j) {
        if (r->stamps[j]-r->stamps[j-1]!=interval(j-1u)) {
            r->index=j;
            return STAMP_ERROR;
        }
    }
    const uint32_t drain = r->finish-r->stamps[SAMPLES-1];
    if (r->last_edge != r->stamps[SAMPLES-1] || drain < COPY_MATCH-TRIGGER_MATCH ||
        drain >= 1024u || r->finish-r->start >= TIMEOUT_TICKS) return DRAIN_ERROR;
    for (unsigned i=0; i<WORDS; ++i) {
        const unsigned ch = i%CHANNELS;
        const uint32_t expected = ch==7u ? 0x82000000u : 0x81000000u | (ch<<20);
        if ((r->raw[i] & 0x87f38000u)!=expected) {
            r->index=i;
            return FIFO_TAG;
        }
    }
    return OK;
}

/* A second implementation of the host detector's 150 x 8 projections.
 * Keep all DMA tags untouched for independent desktop replay. */
static void project(BeaconAcquisition *a)
{
    for (unsigned b=0; b<4; ++b) {
        int64_t carrier=0, harmonic=0, adjacent=0;
        for (unsigned c=0; c<8; ++c) {
            int32_t accum[8]={0};
            for (unsigned j=0; j<150; ++j) {
                const uint32_t raw=sweep_dump.raw[(150*b+j)*8+c];
                const uint32_t v=(raw>>3) & 4095u;
                if (!v || v==4095u) {
                    a->clipped=true;
                    return;
                }
                const int32_t sample=(int32_t)v-2048;
                /* Fixed-width projections. Unroll so the M33 can keep the
                 * independent accumulators live across successive samples. */
#pragma GCC unroll 8
                for (unsigned k=0; k<8; ++k) accum[k]+=sample*sweep_weights[j][k];
            }
            for (unsigned k=0; k<8; ++k) {
                const int32_t v=q5(accum[k]);
                if (k<2) {
                    a->iq[c][b][k]=v;
                    carrier+=sq(v);
                } else {
                    a->harmonics[c][k-2]+=v;
                    if (k<4) harmonic+=sq(v);
                    else adjacent+=sq(v);
                }
            }
        }
        if ((harmonic>sq(108) && 4*harmonic>carrier) || adjacent>16*carrier) a->trigger=true;
    }
}

__attribute__((noinline)) unsigned sweep_decode(void)
{
    volatile SweepDump *r=&sweep_dump;
    /* Unit gains and angles rounded to float as in test/firmware_check.c.
     * No per-board optical calibration is implied by these defaults. */
    static const BeaconCalibration cal = {.channels={
        {0.0f,1}, {.7853981633974483f,1}, {1.5707963267948966f,1}, {2.356194490192345f,1},
        {3.141592653589793f,1}, {3.9269908169872414f,1}, {4.71238898038469f,1}, {5.497787143782138f,1}
    }};
    beacon_prepare_axes(&cal);
    const uint32_t start_ticks=CTIMER2->TC;
    const uint32_t start=SysTick->VAL;
    __DMB();
    BeaconAcquisition a={0};
    project(&a);
    const BeaconObservation obs=decide(&a);
    __DMB();
    r->cycles=(start-SysTick->VAL) & SysTick_LOAD_RELOAD_Msk;
    const uint32_t ticks=CTIMER2->TC-start_ticks;
    r->decode_ticks=ticks;
    /* FRO12M and FRO_HF are independent. Cross-check with the measured
     * ratio over the capture. Do not assume exactly eight core cycles/tick. */
    const uint32_t elapsed=r->finish-r->start;
    const uint64_t actual=(uint64_t)r->cycles*elapsed;
    const uint64_t expected=(uint64_t)r->capture_cycles*ticks;
    const uint64_t margin=expected/100u + (uint64_t)256u*elapsed;
    if (!r->cycles || !ticks || ticks>=TIMER_HZ/10u ||
        actual+margin<expected || actual>expected+margin) return DECODE_TIMEOUT;
    r->clipped=a.clipped;
    r->interference=a.trigger;
    r->detected=obs.detected;
    r->bearing=obs.bearing_rad;
    r->peak=obs.peak_counts;
    r->directionality=obs.directionality;
    uint32_t crc=UINT32_MAX;
    for (unsigned c=0; c<8; ++c) {
        crc=crc32_bytes(crc,a.iq[c],sizeof a.iq[c]);
        crc=crc32_bytes(crc,a.harmonics[c],sizeof a.harmonics[c]);
    }
    r->projection_check=~crc;
    r->coefficients_check=~crc32_bytes(UINT32_MAX,sweep_weights,sizeof sweep_weights);
    return OK;
}

__attribute__((noinline)) void sweep_finish(unsigned error)
{
    volatile SweepDump *r=&sweep_dump;
    r->timer_hz=TIMER_HZ;
    r->core_hz=CORE_HZ;
    r->scans=SAMPLES;
    r->channels=CHANNELS;
    r->index=UINT32_MAX;
    if (!error) error=sweep_validate();
    if (!error) error=sweep_decode();
    r->error=error;
    if (!error) {
        r->crc=0;
        r->crc=~crc32_bytes(UINT32_MAX,r,sizeof *r);
    }
    __DMB();
    r->ready=error ? TAG_ERROR : TAG_OK;
    __DSB();
}

int main(void)
{
    sweep_dump.ready=0;
    unsigned error=CLOCK_FAILURE;
    if (setup_clock()) {
        SysTick->LOAD=SysTick_LOAD_RELOAD_Msk;
        SysTick->VAL=0;
        SysTick->CTRL=SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
        const uint32_t start=SysTick->VAL;
        while (((start-SysTick->VAL) & SysTick_LOAD_RELOAD_Msk)<120u*(CORE_HZ/1000u)) {}
        error=SETUP_FAILURE;
        if (initialize_peripherals() && sweep_arm()) error=sweep_capture();
    }
    sweep_finish(error);
    for (;;) __WFI();
}
