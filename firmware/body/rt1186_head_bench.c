#include "rt1186_head_bench.h"

#include "mission.h"
#include "params.h"
#include "rt1186_navigation_bench.h"

#include "fsl_clock.h"
#include "fsl_iomuxc.h"
#include "fsl_lpuart.h"

enum { HEAD_UART_BAUD = 115200 };

/* Read with the same RAM debugger used for the IMU and gate test. */
static volatile struct {
    bool configured;
    bool fresh;
    bool locked;
    bool detected;
    uint16_t sequence;
    int16_t bearing_cdeg;
    uint8_t quality;
    uint32_t last_received_ms;
    uint32_t max_packet_gap_ms;
    uint32_t accepted;
    uint32_t missed;
    uint32_t bad_candidates;
    uint32_t rejected;
    uint32_t uart_errors;
} rt1186_head_link;

static HeadByteStream stream;
static BodyMission head_mission;
static volatile const uint32_t *clock_ms;

void LPUART1_IRQHandler(void)
{
    const uint32_t flags = LPUART_GetStatusFlags(LPUART1);
    const uint32_t errors = flags & (kLPUART_RxOverrunFlag | kLPUART_NoiseErrorFlag |
                                     kLPUART_FramingErrorFlag | kLPUART_ParityErrorFlag);
    if (errors != 0u) {
        ++rt1186_head_link.uart_errors;
        LPUART1->FIFO |= LPUART_FIFO_RXFLUSH_MASK;
        (void)LPUART_ClearStatusFlags(LPUART1, errors);
        stream.used = 0;
        body_mission_head_link_error(&head_mission);
        rt1186_navigation_bench_link_error();
    } else {
        const uint32_t previous_bad = stream.bad_candidates;
        const uint8_t waiting = LPUART_GetRxFifoCount(LPUART1);
        for (uint8_t i = 0; i < waiting; ++i) {
            const uint8_t *frame = head_stream_push(&stream, LPUART_ReadByte(LPUART1));
            if (!frame) {
                continue;
            }
            const bool already_received = head_mission.has_sequence;
            const uint16_t previous_sequence = head_mission.received.sequence;
            const uint32_t previous_time = head_mission.received_ms;
            const uint32_t now = *clock_ms;
            /* Navigation owns a different mission and must see stale frames
             * as well, so it can immediately discard an established lock. */
            rt1186_navigation_bench_receive(frame, now);
            if (!body_mission_receive(&head_mission, frame, HEAD_FRAME_SIZE, now)) {
                ++rt1186_head_link.rejected;
                continue;
            }
            const HeadFrame received = head_mission.received;
            if (already_received) {
                const uint16_t advance = (uint16_t)(received.sequence - previous_sequence);
                rt1186_head_link.missed += (uint32_t)advance - 1u;
                const uint32_t gap = now - previous_time;
                if (gap > rt1186_head_link.max_packet_gap_ms) {
                    rt1186_head_link.max_packet_gap_ms = gap;
                }
            }
            ++rt1186_head_link.accepted;
            rt1186_head_link.last_received_ms = now;
            rt1186_head_link.sequence = received.sequence;
            rt1186_head_link.bearing_cdeg = received.bearing_cdeg;
            rt1186_head_link.quality = received.quality;
        }
        rt1186_head_link.bad_candidates = stream.bad_candidates;
        rt1186_navigation_bench_note_bad_candidates(stream.bad_candidates - previous_bad);
    }
    SDK_ISR_EXIT_BARRIER;
}

void rt1186_head_bench_init(volatile const uint32_t *time_ms)
{
    clock_ms = time_ms;
    body_mission_init(&head_mission, HEAD_BENCH_SESSION, *time_ms);
    if (!body_mission_set_head_transport(&head_mission,
            RT1186_BENCH_HEAD_TRANSPORT_MS + RT1186_BENCH_HEAD_UNCERTAINTY_MS)) {
        return;
    }

    /* J41 2–3 routes this input to J1-2, away from the MCU-Link UART TX. */
    IOMUXC_SetPinConfig(IOMUXC_GPIO_AON_09_LPUART1_RXD,
                        IOMUXC_AON_SW_PAD_CTL_PAD_PUE_MASK | IOMUXC_AON_SW_PAD_CTL_PAD_PUS_MASK);
    IOMUXC_SetPinMux(IOMUXC_GPIO_AON_09_LPUART1_RXD, 1u);
    lpuart_config_t uart;
    LPUART_GetDefaultConfig(&uart);
    uart.baudRate_Bps = HEAD_UART_BAUD;
    uart.rxFifoWatermark = 0;
    uart.enableRx = true;
    if (LPUART_Init(LPUART1, &uart, CLOCK_GetRootClockFreq(kCLOCK_Root_Lpuart0102)) != kStatus_Success) {
        return;
    }
    NVIC_ClearPendingIRQ(LPUART1_IRQn);
    NVIC_SetPriority(LPUART1_IRQn, RT1186_BENCH_IRQ_PRIORITY);
    if (EnableIRQ(LPUART1_IRQn) != kStatus_Success) {
        return;
    }
    LPUART_EnableInterrupts(LPUART1, kLPUART_RxDataRegFullInterruptEnable | kLPUART_RxOverrunInterruptEnable |
                                     kLPUART_FramingErrorInterruptEnable | kLPUART_NoiseErrorInterruptEnable |
                                     kLPUART_ParityErrorInterruptEnable);
    rt1186_head_link.configured = true;
}

bool rt1186_head_bench_tick(uint32_t now_ms)
{
    const bool fresh = body_mission_head_current(&head_mission, now_ms);
    const bool locked = fresh && head_mission.lock_frames >= HEAD_LOCK_FRAMES;
    rt1186_head_link.fresh = fresh;
    rt1186_head_link.detected = fresh && head_mission.received.detected;
    rt1186_head_link.locked = locked;
    return locked;
}
