/* Stationary SRF1. Link this only from sweep_continuous.c with the paired
 * receive-only shadow. Use the same SPI GPIO assignments as the NRF1 bench. */
#if !defined(SWEEP_RADIO_FIXTURE) || SI24_BENCH_CHANNEL != 42 || !defined(RADIO_NRF24L01)
#error "SRF1 requires an explicit, paired nRF24L01 bench build"
#endif
#include "si24_bench_bus.h"
#include "observation_link.h"
#include "../common/sweep_session.h"

enum { RF_INIT = 14, RF_BUSY, RF_ENCODE, RF_SUBMIT, RF_LATE, RF_STATUS, RF_DRAIN, RF_COUNT };
_Static_assert(BATCH==(int)SWEEP_BURST && HEAD_FRAME_SIZE==16 && TIMER_HZ==12000000,"SRF1 parameters");
static Si24Link sweep_radio;
static uint32_t tx_edge;
typedef struct {
    uint32_t tag, version, session, channel, submitted, completed, errors, stream;
    uint32_t max_submit, max_transfer, max_finish, first, last, end, capture_crc, crc;
} SweepTx;
_Static_assert(sizeof(SweepTx)==64,"SRF1 TX layout");
volatile SweepTx sweep_tx;

__attribute__((noinline)) void sweep_tx_start(void)
{
    sweep_tx=(SweepTx){.version=1u,.session=SWEEP_SESSION,.channel=SI24_BENCH_CHANNEL,
                       .stream=UINT32_C(2166136261)};
    tx_edge=0u;
}

/* Age at submission is conservatively rounded to 4 ms for all windows.
 * Half a 4 ms window plus <1.5 ms sharing a nominal 12 MHz timebase still
 * fits at -3%. RF flight time and receiver polling are a separate budget.
 * A deadline violation invalidates the entire capture, even if CE pulsed. */
__attribute__((noinline)) unsigned sweep_tx_offer(const BeaconObservation *obs, uint32_t edge, unsigned seq)
{
    if (stream_stop || irq_error) return stream_stop ? MANUAL : irq_error;
    if (!sweep_radio.ready || sweep_radio.transmitting) return RF_BUSY;
    if (!obs || seq!=sweep_tx.submitted+1u || seq>SWEEP_BURST ||
        sweep_tx.completed!=sweep_tx.submitted) return RF_COUNT;
    uint8_t frame[HEAD_FRAME_SIZE];
    if (!observation_encode(obs,SWEEP_SESSION,(uint16_t)seq,SWEEP_AGE,frame)) return RF_ENCODE;
    const uint32_t before=CTIMER2->TC;
    if (before-edge>=DEPTH*HALF_TICKS) return RF_LATE;
    if (!si24_begin_send(&sweep_radio,frame)) return RF_SUBMIT;
    const uint32_t after=CTIMER2->TC;
    tx_edge=edge;
    if (seq==1u) sweep_tx.first=after;
    sweep_tx.last=after;
    const uint32_t lag=after-edge;
    if (lag>sweep_tx.max_submit) sweep_tx.max_submit=lag;
    if (after-before>sweep_tx.max_transfer) sweep_tx.max_transfer=after-before;
    uint32_t hash=sweep_tx.stream;
    for (unsigned i=0; i<HEAD_FRAME_SIZE; ++i) hash=(hash^frame[i])*UINT32_C(16777619);
    sweep_tx.stream=hash;
    sweep_tx.submitted=seq;
    if (lag>=DEPTH*HALF_TICKS) return RF_LATE;
    return irq_error;
}

__attribute__((noinline)) unsigned sweep_tx_service(void)
{
    if (stream_stop || irq_error) return stream_stop ? MANUAL : irq_error;
    if (!sweep_radio.transmitting) return NONE;
    const Si24Result status=si24_finish_send(&sweep_radio);
    if (status!=SI24_IDLE && status!=SI24_FRAME) return RF_STATUS;
    const uint32_t now=CTIMER2->TC, lag=now-tx_edge;
    if (lag>=4u*HALF_TICKS) return RF_DRAIN;
    if (status==SI24_FRAME) {
        ++sweep_tx.completed;
        if (lag>sweep_tx.max_finish) sweep_tx.max_finish=lag;
        sweep_tx.end=now;
    }
    return irq_error;
}

__attribute__((noinline)) unsigned sweep_tx_drain(void)
{
    for (unsigned i=0; i<128u && sweep_radio.transmitting; ++i) {
        const unsigned status=sweep_tx_service();
        if (status) return status;
    }
    if (sweep_radio.transmitting) return RF_DRAIN;
    return sweep_tx.submitted==SWEEP_BURST && sweep_tx.completed==SWEEP_BURST ? NONE : RF_COUNT;
}

__attribute__((noinline)) void sweep_tx_commit(void)
{
    sweep_tx.errors=stream_dump.error;
    if (!sweep_tx.errors && (sweep_tx.submitted!=SWEEP_BURST ||
        sweep_tx.completed!=SWEEP_BURST || stream_dump.tag!=SWC_OK)) sweep_tx.errors=RF_COUNT;
    sweep_tx.capture_crc=stream_dump.crc;
    if (!sweep_tx.errors) sweep_tx.crc=checksum(&sweep_tx,sizeof sweep_tx);
    __DMB();
    sweep_tx.tag=sweep_tx.errors ? UINT32_C(0x45465253) : SWEEP_SESSION;
    __DSB();
}
