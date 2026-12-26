#include "board.h"
#include "fsl_iomuxc.h"
#include "fsl_rgpio.h"
#include "params.h"
#include "si24_bench_bus.h"
#include "si24_observation.h"

/* Receive-only FRDM fixture. No PWM, motor command or watchdog servicing. */
volatile struct {
    bool configured, fault, fresh, detected, locked;
    uint32_t polls, frames, gaps, missed, max_gap_ms, last_frame_ms, now_ms;
    uint16_t sequence, age_ms;
    int16_t bearing_cdeg;
    uint8_t quality;
} radio_rx;

#ifdef RADIO_NRF24L01
/* Raw SWD capture, single boot. Rebuild the source frame including CRC
 * from the accepted fields. Never wrap or overwrite an earlier run. */
typedef struct {
    uint32_t arrival;
    uint16_t sequence, age;
    int16_t bearing;
    uint8_t quality, lock;
    uint16_t range_mm;
    uint8_t detected, reserved;
} NrfRecord;

_Static_assert(sizeof(NrfRecord) == 16, "NRF1 record format");
volatile struct {
    uint32_t session, channel, count, overflow;
    NrfRecord frames[NRF_WINDOWS];
} nrf_trace;

__attribute__((noinline))
void nrf_record(const BodyMission *m)
{
    const uint32_t index = nrf_trace.count;
    if (index >= NRF_WINDOWS) {
        ++nrf_trace.overflow;
        return;
    }
    const HeadFrame *f = &m->received;
    nrf_trace.frames[index] = (NrfRecord){
        m->received_ms, f->sequence, f->sample_age_ms, f->bearing_cdeg, f->quality,
        m->lock_frames, f->range_mm, (uint8_t)f->detected, 0u
    };
    __DMB();
    nrf_trace.count = index + 1u;
}
#endif

static void gate_off(void)
{
    CLOCK_EnableClock(kCLOCK_Iomuxc1);
    CLOCK_EnableClock(kCLOCK_Iomuxc2);
    CLOCK_EnableClock(kCLOCK_Gpio4);
    const rgpio_pin_config_t low = {.pinDirection = kRGPIO_DigitalOutput, .outputLogic = 0u};
    RGPIO_PinInit(RGPIO4, 12u, &low);
    RGPIO_PinInit(RGPIO4, 16u, &low);
    IOMUXC_SetPinMux(IOMUXC_GPIO_AD_12_GPIO4_IO12, 0u);
    IOMUXC_SetPinMux(IOMUXC_GPIO_AD_16_GPIO4_IO16, 0u);
}

int main(void)
{
    BOARD_CommonSetting();
    BOARD_ConfigMPU();
    BOARD_InitBootClocks();
    gate_off();
    SysTick->LOAD = SysTick_LOAD_RELOAD_Msk;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
    Si24Link link;
    BodyMission mission;
    body_mission_init(&mission, RADIO_BENCH_SESSION, 0u);
    if (body_mission_set_head_transport(&mission, 6u) && si24_bench_open(&link)) {
        radio_rx.configured = true;
#ifdef RADIO_NRF24L01
        nrf_trace.session = RADIO_BENCH_SESSION;
        nrf_trace.channel = SI24_BENCH_CHANNEL;
#endif
        uint32_t previous = link.last_poll_ms;
        for (;;) {
            const uint32_t now = link.bus.millis(link.bus.context);
            if (now == previous) continue;
            previous = now;
            radio_rx.now_ms = now;
            ++radio_rx.polls;
            const Si24Result result = si24_observation_step(&link, &mission);
            if (result == SI24_FAULT) break;
            if (result == SI24_GAP) ++radio_rx.gaps;
            if (result == SI24_FRAME) {
#ifdef RADIO_NRF24L01
                nrf_record(&mission);
#endif
                if (radio_rx.frames != 0u) {
                    const uint32_t gap = mission.received_ms - radio_rx.last_frame_ms;
                    if (gap > radio_rx.max_gap_ms) radio_rx.max_gap_ms = gap;
                    radio_rx.missed += (uint32_t)(uint16_t)(mission.received.sequence - radio_rx.sequence) - 1u;
                }
                ++radio_rx.frames;
                radio_rx.last_frame_ms = mission.received_ms;
                radio_rx.sequence = mission.received.sequence;
                radio_rx.age_ms = mission.received.sample_age_ms;
                radio_rx.bearing_cdeg = mission.received.bearing_cdeg;
                radio_rx.quality = mission.received.quality;
            }
            const bool fresh = body_mission_head_current(&mission, link.bus.millis(link.bus.context));
            radio_rx.fresh = fresh;
            radio_rx.locked = fresh && mission.lock_frames >= HEAD_LOCK_FRAMES;
            radio_rx.detected = fresh && mission.received.detected;
        }
    }
    radio_rx.fault = true;
    radio_rx.fresh = radio_rx.detected = radio_rx.locked = false;
    for (;;) __WFI();
}
