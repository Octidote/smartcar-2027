#include "head_battery.h"
#include "mcxa153_capture.h"
#include "observation_link.h"

#include "fsl_clock.h"
#include "fsl_lpuart.h"
#include "fsl_port.h"
#include "fsl_spc.h"
#ifdef SI24_BENCH_CHANNEL
#include "si24_bench_bus.h"
static Si24Link radio;
static volatile uint32_t radio_tx_complete;
#endif

#if defined(HEAD_BENCH_ALIAS_DIAGNOSTIC) && !defined(HEAD_BENCH_DIAGNOSTICS)
#error "The alternate sample rate is for calibration captures only"
#endif

enum {
    CORE_HZ = 96000000,
    UART_BAUD = 115200,
#if defined(HEAD_BENCH_COHERENT) || defined(TEST_STREAM_COHERENT)
#if !defined(HEAD_BENCH_COHERENT) || !defined(TEST_STREAM_COHERENT) || !defined(HEAD_BENCH_150K) || \
    !defined(HEAD_BENCH_QUEUED) || !defined(HEAD_BENCH_DIRECT_3V3) || defined(SI24_BENCH_CHANNEL) || \
    defined(HEAD_BENCH_GAINS) || defined(HEAD_BENCH_DIAGNOSTICS) || defined(HEAD_BENCH_SNAPSHOT)
#error "Coherent decoder is restricted to the isolated 150k UART bench"
#endif
    BENCH_SESSION = 0x31484357, /* WCH1. Never use the vehicle bench session. */
#elif defined(RADIO_NRF24L01)
#if !defined(SI24_BENCH_CHANNEL) || !defined(HEAD_BENCH_QUEUED) || !defined(HEAD_BENCH_DIRECT_3V3) || \
    !defined(HEAD_BENCH_REJECT_10K) || !defined(HEAD_BENCH_CARRIER_CHECK) || defined(HEAD_BENCH_150K) || \
    defined(HEAD_BENCH_GAINS) || defined(HEAD_BENCH_DIAGNOSTICS) || defined(HEAD_BENCH_SNAPSHOT)
#error "NRF1 is restricted to the direct 160k optical bench"
#endif
    BENCH_SESSION = RADIO_BENCH_SESSION,
#else
    BENCH_SESSION = 1,
#endif
    CORE_CYCLES_PER_MS = CORE_HZ / 1000,
    WINDOW_HALF_AGE_MS = 1000 * BEACON_SAMPLES / (2 * BEACON_SAMPLE_HZ),
};

/* D1 is the bench zero. The drawing numbers D1–D8 counterclockwise.
 * Gains and detection thresholds still need calibration with the actual beacon. */
static const BeaconCalibration bench_calibration = {
    .channels = {
        {0.0f, 1.0f}, {0.78539816f, 1.0f}, {1.57079633f, 1.0f}, {2.35619449f, 1.0f},
        {3.14159265f, 1.0f}, {-2.35619449f, 1.0f}, {-1.57079633f, 1.0f}, {-0.78539816f, 1.0f},
    },
    .min_amplitude_counts = 12.0f,
#if defined(HEAD_BENCH_ALIAS_DIAGNOSTIC)
    .min_tone_fraction = 0.48f, /* Wider 1.6 ms diagnostic blocks attenuate detuned carriers. */
#else
    .min_tone_fraction = 0.54f,
#endif
    .min_directionality = 0.55f,
#if defined(HEAD_BENCH_CARRIER_CHECK)
    .check_carrier_phase = true,
#endif
#if defined(HEAD_BENCH_BEARING_CHECK)
    .check_bearing_consistency = true,
#endif
};

enum BenchState {
    BENCH_SETUP,
    BENCH_CLOCK_ERROR,
    BENCH_UART_ERROR,
    BENCH_CAPTURE_START_ERROR,
    BENCH_RUNNING,
    BENCH_CAPTURE_LOSS,
    BENCH_BATTERY_READ_ERROR,
    BENCH_BATTERY_REJECTED,
    BENCH_RADIO_ERROR,
#ifdef RADIO_NRF24L01
    BENCH_RADIO_READY,
#endif
#ifdef HEAD_BENCH_COHERENT
    BENCH_COHERENT_READY,
#endif
#ifdef HEAD_BENCH_SNAPSHOT
    BENCH_SNAPSHOT_READY,
#endif
};

/* Read through SWD after stopping. SysTick runs at the core clock without IRQs. */
static volatile struct {
    enum BenchState state;
    uint32_t complete_windows;
    uint32_t detections;
    uint32_t skipped_uart_frames;
    uint32_t capture_losses;
    uint32_t capture_restarts;
    uint32_t max_loop_cycles;
    uint32_t max_battery_pause_cycles;
    uint16_t battery_mv;
    float last_peak_counts;
    bool terminal_loss_tx_failed;
} bench_stats;

#ifdef HEAD_BENCH_COHERENT
/* Only the isolated WCH1 build exposes this SWD record. Snapshot with
 * the CPU halted. Times start at entry to the final DMA interrupt. */
volatile struct {
    uint32_t windows, late, max_decode_cycles, max_packet_cycles;
    uint32_t age_bins[3], last_sequence;
} coherent_stats;

__attribute__((noinline))
bool coherent_drain(const uint8_t frame[HEAD_FRAME_SIZE], unsigned next_byte)
{
    const uint32_t start = SysTick->VAL;
    while (next_byte < HEAD_FRAME_SIZE ||
           !(LPUART_GetStatusFlags(LPUART0) & kLPUART_TransmissionCompleteFlag)) {
        if (((start - SysTick->VAL) & SysTick_LOAD_RELOAD_Msk) >= 5u * CORE_CYCLES_PER_MS)
            return false;
        if (next_byte < HEAD_FRAME_SIZE &&
            (LPUART_GetStatusFlags(LPUART0) & kLPUART_TxDataRegEmptyFlag))
            LPUART_WriteByte(LPUART0, frame[next_byte++]);
    }
    return true;
}

/* Keep the actual application packet boundary callable in ELF replay. */
__attribute__((noinline))
bool coherent_packet(const BeaconObservation *observation, uint16_t sequence, uint32_t end,
                     uint8_t frame[HEAD_FRAME_SIZE])
{
    const uint32_t cycles = (end - SysTick->VAL) & SysTick_LOAD_RELOAD_Msk;
    if (cycles > coherent_stats.max_decode_cycles) coherent_stats.max_decode_cycles = cycles;
    /* The capture queue holds 8 x 200 us. A delayed publication must
     * invalidate the bearing even if the acquisition itself finished. */
    const uint32_t limit = 8u * CORE_CYCLES_PER_MS / 5u;
    const uint32_t extra = (cycles + CORE_CYCLES_PER_MS / 2u) / CORE_CYCLES_PER_MS;
    const uint16_t age = (uint16_t)(WINDOW_HALF_AGE_MS + extra);
    const BeaconObservation none = {0};
    bool ok = cycles < limit && observation_encode(observation, BENCH_SESSION, sequence, age, frame);
    const uint32_t finish = (end - SysTick->VAL) & SysTick_LOAD_RELOAD_Msk;
    if (finish > coherent_stats.max_packet_cycles) coherent_stats.max_packet_cycles = finish;
    if (!ok || finish >= limit) {
        ++coherent_stats.late;
        ok = observation_encode(&none, BENCH_SESSION, sequence, 0u, frame);
    } else {
        ++coherent_stats.age_bins[extra];
    }
    coherent_stats.last_sequence = sequence;
    ++coherent_stats.windows;
    return ok;
}
#endif

#ifdef RADIO_NRF24L01
/* SWD stats for one finite, stationary run. Keep the time from last DMA
 * IRQ to completed encoding below the lifetime of the eight queue slots.
 * Count partial milliseconds upwards; the receiver budgets SPI separately. */
volatile struct {
    uint32_t windows, late, max_packet_cycles, last_sequence;
    uint32_t session, channel, stream_check, completed;
} nrf_stats;

/* FNV-1a to pair all submitted bytes with one receiver capture.
 * Completion is separate. A radio transmission never implies delivery. */
__attribute__((noinline))
void nrf_submitted(const uint8_t frame[HEAD_FRAME_SIZE])
{
    uint32_t check = nrf_stats.stream_check;
    for (unsigned j = 0; j < HEAD_FRAME_SIZE; ++j)
        check = (check ^ frame[j]) * UINT32_C(16777619);
    nrf_stats.stream_check = check;
}

__attribute__((noinline))
bool nrf_packet(const BeaconObservation *observation, uint16_t sequence, uint32_t end,
                uint8_t frame[HEAD_FRAME_SIZE])
{
    const uint32_t elapsed = (end - SysTick->VAL) & SysTick_LOAD_RELOAD_Msk;
    const uint32_t limit = 8u * CORE_CYCLES_PER_MS / 5u;
    const uint16_t age = (uint16_t)(WINDOW_HALF_AGE_MS +
        (elapsed + CORE_CYCLES_PER_MS - 1u) / CORE_CYCLES_PER_MS);
    bool ok = elapsed < limit && observation_encode(observation, BENCH_SESSION, sequence, age, frame);
    const uint32_t finish = (end - SysTick->VAL) & SysTick_LOAD_RELOAD_Msk;
    if (finish > nrf_stats.max_packet_cycles) nrf_stats.max_packet_cycles = finish;
    if (!ok || finish >= limit) {
        const BeaconObservation none = {0};
        ++nrf_stats.late;
        ok = observation_encode(&none, BENCH_SESSION, sequence, 0u, frame);
    }
    nrf_stats.last_sequence = sequence;
    ++nrf_stats.windows;
    return ok;
}
#endif

#include "mcxa153_clock.h"

#if !defined(SI24_BENCH_CHANNEL) && !defined(HEAD_BENCH_SNAPSHOT)
static bool setup_uart(void)
{
    /* U200 pin 52 is J202-7 TX. Leave pin 51 alone for SWO/bootloader RX. */
    CLOCK_EnableClock(kCLOCK_GatePORT0);
    const port_pin_config_t tx = {.mux = kPORT_MuxAlt2, .inputBuffer = kPORT_InputBufferDisable};
    PORT_SetPinConfig(PORT0, 3u, &tx);
    CLOCK_AttachClk(kFRO12M_to_LPUART0);
    CLOCK_SetClockDiv(kCLOCK_DivLPUART0, 1u);
    lpuart_config_t uart;
    LPUART_GetDefaultConfig(&uart);
    uart.baudRate_Bps = UART_BAUD;
    uart.enableTx = true;
    return LPUART_Init(LPUART0, &uart, CLOCK_GetLpuartClkFreq(0u)) == kStatus_Success;
}
#endif

static void stop_with_state(enum BenchState state)
{
    bench_stats.state = state;
    for (;;) {
        __WFI();
    }
}

#if !defined(HEAD_BENCH_DIRECT_3V3) || !defined(HEAD_BENCH_DIAGNOSTICS)
static void wait_since(uint32_t start, uint32_t milliseconds)
{
    while (((start - SysTick->VAL) & SysTick_LOAD_RELOAD_Msk) < CORE_CYCLES_PER_MS * milliseconds) {
    }
}
#endif

#if !defined(HEAD_BENCH_DIAGNOSTICS)
static bool send_loss_frame(uint16_t sequence)
{
    uint8_t loss[HEAD_FRAME_SIZE];
    const BeaconObservation absent = {0};
    if (!observation_encode(&absent, BENCH_SESSION, sequence, 0u, loss)) {
        return false;
    }
#ifdef SI24_BENCH_CHANNEL
    /* Capture is stopped here. Finish any packet already on the air. */
    for (unsigned i = 0; radio.transmitting && i < 32u; ++i) {
        radio.bus.wait_us(NULL, 15u);
        if (si24_finish_send(&radio) == SI24_FAULT) return false;
    }
    return si24_send(&radio, loss);
#else
    const uint32_t start = SysTick->VAL;
    const uint32_t timeout = CORE_CYCLES_PER_MS * 5u;
    /* Abort any remaining software-queued observation bytes. The receiver
     * rejects the incomplete frame and resynchronizes on the loss frame. */
    for (unsigned i = 0; i < HEAD_FRAME_SIZE; ++i) {
        while ((LPUART_GetStatusFlags(LPUART0) & kLPUART_TxDataRegEmptyFlag) == 0u) {
            if (((start - SysTick->VAL) & SysTick_LOAD_RELOAD_Msk) >= timeout) {
                return false;
            }
        }
        LPUART_WriteByte(LPUART0, loss[i]);
    }
    while ((LPUART_GetStatusFlags(LPUART0) & kLPUART_TransmissionCompleteFlag) == 0u) {
        if (((start - SysTick->VAL) & SysTick_LOAD_RELOAD_Msk) >= timeout) {
            return false;
        }
    }
    return true;
#endif
}
#endif

#if !defined(HEAD_BENCH_DIRECT_3V3)
static enum BenchState sample_battery(HeadBattery *battery)
{
    uint16_t counts = 0;
    const bool valid = mcxa153_capture_read_battery(&counts);
    const bool allowed = head_battery_update(battery, valid, counts);
    bench_stats.battery_mv = battery->estimated_mv;
    if (allowed) {
        return BENCH_RUNNING;
    }
    return valid ? BENCH_BATTERY_REJECTED : BENCH_BATTERY_READ_ERROR;
}
#endif

int main(void)
{
    if (!setup_clock()) {
        stop_with_state(BENCH_CLOCK_ERROR);
    }
#if !defined(SI24_BENCH_CHANNEL) && !defined(HEAD_BENCH_SNAPSHOT)
    if (!setup_uart()) {
        stop_with_state(BENCH_UART_ERROR);
    }
#endif
    SysTick->LOAD = SysTick_LOAD_RELOAD_Msk;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
#ifdef HEAD_BENCH_SNAPSHOT
    /* Let the analog bias settle. The timer wraps after about 175 ms. */
    const uint32_t settle = SysTick->VAL;
    while (((settle - SysTick->VAL) & SysTick_LOAD_RELOAD_Msk) < 120u * CORE_CYCLES_PER_MS) {
    }
#endif
#if !defined(HEAD_BENCH_DIRECT_3V3) || !defined(HEAD_BENCH_DIAGNOSTICS)
    const uint32_t boot_start = SysTick->VAL;
#endif
#if !defined(HEAD_BENCH_DIRECT_3V3)
    enum { BATTERY_SETTLE_MS = 30, BATTERY_PERIOD_WINDOWS = 50 };
    wait_since(boot_start, BATTERY_SETTLE_MS);
    HeadBattery battery = {0};
    const enum BenchState startup_battery = sample_battery(&battery);
    if (startup_battery != BENCH_RUNNING) {
        stop_with_state(startup_battery);
    }
#endif
#if !defined(HEAD_BENCH_DIAGNOSTICS)
    _Static_assert(CORE_CYCLES_PER_MS * HEAD_BOOT_QUIET_MS < SysTick_LOAD_RELOAD_Msk,
                   "Boot quiet time must fit in one SysTick cycle");
    wait_since(boot_start, HEAD_BOOT_QUIET_MS);
#endif
#ifdef SI24_BENCH_CHANNEL
    if (!si24_bench_open(&radio)) stop_with_state(BENCH_RADIO_ERROR);
#ifdef RADIO_NRF24L01
    nrf_stats.session = BENCH_SESSION;
    nrf_stats.channel = SI24_BENCH_CHANNEL;
    nrf_stats.stream_check = UINT32_C(2166136261);
#endif
#endif
#ifdef HEAD_BENCH_QUEUED
    beacon_prepare_axes(&bench_calibration);
#endif
    if (!mcxa153_capture_start()) {
        stop_with_state(BENCH_CAPTURE_START_ERROR);
    }
    bench_stats.state = BENCH_RUNNING;

    const BeaconCalibration *calibration = &bench_calibration;
#ifdef HEAD_BENCH_GAINS
    const float channel_gains[] = {HEAD_BENCH_GAINS};
    _Static_assert(sizeof channel_gains / sizeof channel_gains[0] == BEACON_CHANNELS,
                   "Provide exactly one gain per optical channel");
    BeaconCalibration calibrated = bench_calibration;
    for (unsigned channel = 0; channel < BEACON_CHANNELS; ++channel) {
        calibrated.channels[channel].gain_correction = channel_gains[channel];
    }
    calibration = &calibrated;
#endif
    BeaconObservation observation;
#ifdef HEAD_BENCH_SNAPSHOT
    BeaconCaptureStatus status;
    do {
        status = mcxa153_capture_poll(calibration, &observation, NULL, NULL);
    } while (status == BEACON_ACQUIRING);
    mcxa153_capture_stop();
    if (status != BEACON_WINDOW_READY) {
        ++bench_stats.capture_losses;
        stop_with_state(BENCH_CAPTURE_LOSS);
    }
    ++bench_stats.complete_windows;
    stop_with_state(BENCH_SNAPSHOT_READY);
    return 0;
#else
#if defined(HEAD_BENCH_DIAGNOSTICS)
    enum { DIAGNOSTICS_PERIOD_WINDOWS = 8 };
    BeaconDiagnostics diagnostics;
    uint8_t frame[BEACON_DIAGNOSTIC_FRAME_SIZE];
#else
    HeadCaptureRecovery recovery = {0};
    uint8_t frame[HEAD_FRAME_SIZE];
#endif
    unsigned next_byte = sizeof frame;
#ifdef HEAD_BENCH_COHERENT
    enum { WCH_WINDOWS = 2500 };
#endif
    uint32_t last_poll = SysTick->VAL;
    for (;;) {
        uint32_t now = SysTick->VAL;
        uint32_t loop_cycles = (last_poll - now) & SysTick_LOAD_RELOAD_Msk;
        last_poll = now;
        if (loop_cycles > bench_stats.max_loop_cycles) {
            bench_stats.max_loop_cycles = loop_cycles;
        }

#if defined(HEAD_BENCH_DIAGNOSTICS)
        BeaconDiagnostics *reading = bench_stats.complete_windows % DIAGNOSTICS_PERIOD_WINDOWS ==
                                     DIAGNOSTICS_PERIOD_WINDOWS - 1u ? &diagnostics : NULL;
        uint32_t *end_stamp = NULL;
#else
        BeaconDiagnostics *reading = NULL;
        uint32_t window_end_cycles;
        uint32_t *end_stamp = &window_end_cycles;
#endif
        const BeaconCaptureStatus status = mcxa153_capture_poll(calibration, &observation, reading, end_stamp);
        if (status == BEACON_WINDOW_DISCARDED) {
            ++bench_stats.capture_losses;
#if defined(HEAD_BENCH_DIAGNOSTICS)
            /* Keep calibration runs contiguous and preserve the first failure for SWD. */
            stop_with_state(BENCH_CAPTURE_LOSS);
#else
            const bool may_restart = head_capture_note_loss(&recovery);
            if (!send_loss_frame(recovery.sequence)) {
#ifdef SI24_BENCH_CHANNEL
                stop_with_state(BENCH_RADIO_ERROR);
#else
                stop_with_state(BENCH_UART_ERROR);
#endif
            }
            next_byte = sizeof frame;
            if (!may_restart || !mcxa153_capture_start()) {
                stop_with_state(BENCH_CAPTURE_LOSS);
            }
            ++bench_stats.capture_restarts;
            last_poll = SysTick->VAL;
            continue;
#endif
        }
        if (status == BEACON_WINDOW_READY) {
            ++bench_stats.complete_windows;
#if !defined(HEAD_BENCH_DIAGNOSTICS)
            head_capture_note_window(&recovery);
#endif
#if !defined(HEAD_BENCH_DIRECT_3V3)
            if (bench_stats.complete_windows % BATTERY_PERIOD_WINDOWS == 0u) {
                const uint32_t pause_start = SysTick->VAL;
                mcxa153_capture_stop();
                enum BenchState power_check = sample_battery(&battery);
                if (power_check == BENCH_RUNNING && !mcxa153_capture_start()) {
                    power_check = BENCH_CAPTURE_START_ERROR;
                }
                if (power_check != BENCH_RUNNING) {
#if !defined(HEAD_BENCH_DIAGNOSTICS)
                    /* The bus may still work on a failing battery. Give the
                     * body a chance to stop before its last observation expires. */
                    (void)head_capture_note_loss(&recovery);
                    bench_stats.terminal_loss_tx_failed = !send_loss_frame(recovery.sequence);
#endif
                    stop_with_state(power_check);
                }
                last_poll = SysTick->VAL;
                const uint32_t pause_cycles = (pause_start - last_poll) & SysTick_LOAD_RELOAD_Msk;
                if (pause_cycles > bench_stats.max_battery_pause_cycles) {
                    bench_stats.max_battery_pause_cycles = pause_cycles;
                }
            }
#endif
            bench_stats.detections += (uint32_t)observation.detected;
            bench_stats.last_peak_counts = observation.peak_counts;
#if defined(HEAD_BENCH_DIAGNOSTICS)
            if (reading && next_byte == sizeof frame) {
                beacon_diagnostics_encode(reading, bench_stats.complete_windows, bench_stats.battery_mv, frame);
                next_byte = 0;
            } else if (reading) {
                ++bench_stats.skipped_uart_frames;
            }
#else
#ifdef HEAD_BENCH_COHERENT
            if (next_byte == sizeof frame &&
                coherent_packet(&observation, recovery.sequence, window_end_cycles, frame)) {
#elif defined(RADIO_NRF24L01)
            if (next_byte == sizeof frame &&
                nrf_packet(&observation, recovery.sequence, window_end_cycles, frame)) {
#else
            const uint32_t elapsed_cycles = (window_end_cycles - SysTick->VAL) & SysTick_LOAD_RELOAD_Msk;
            const uint16_t age_ms = (uint16_t)(WINDOW_HALF_AGE_MS +
                (elapsed_cycles + CORE_CYCLES_PER_MS / 2u) / CORE_CYCLES_PER_MS);
            if (next_byte == sizeof frame &&
                observation_encode(&observation, BENCH_SESSION, recovery.sequence,
                                   age_ms, frame)) {
#endif
                next_byte = 0;
            } else {
                ++bench_stats.skipped_uart_frames;
            }
#endif
        }
#ifdef SI24_BENCH_CHANNEL
        if (radio.transmitting) {
            const Si24Result result = si24_finish_send(&radio);
            if (result == SI24_FAULT) stop_with_state(BENCH_RADIO_ERROR);
            if (result == SI24_FRAME) ++radio_tx_complete;
        }
        if (next_byte == 0u) {
            if (!si24_begin_send(&radio, frame)) stop_with_state(BENCH_RADIO_ERROR);
#ifdef RADIO_NRF24L01
            nrf_submitted(frame);
#endif
            next_byte = sizeof frame;
        }
#ifdef RADIO_NRF24L01
        if (bench_stats.complete_windows == NRF_WINDOWS) {
            mcxa153_capture_stop();
            for (unsigned i = 0; radio.transmitting && i < 32u; ++i) {
                radio.bus.wait_us(NULL, 15u);
                const Si24Result result = si24_finish_send(&radio);
                if (result == SI24_FAULT) stop_with_state(BENCH_RADIO_ERROR);
                if (result == SI24_FRAME) ++radio_tx_complete;
            }
            nrf_stats.completed = radio_tx_complete;
            stop_with_state(radio.transmitting ? BENCH_RADIO_ERROR : BENCH_RADIO_READY);
        }
#endif
#else
        if (next_byte < sizeof frame && (LPUART_GetStatusFlags(LPUART0) & kLPUART_TxDataRegEmptyFlag) != 0u) {
            LPUART_WriteByte(LPUART0, frame[next_byte++]);
        }
#ifdef HEAD_BENCH_COHERENT
        /* Freeze one ten-second run. Drain the last record before SWD inspection.
         * No operator timing, partial final frame or DMA while halted. */
        if (bench_stats.complete_windows == WCH_WINDOWS) {
            mcxa153_capture_stop();
            if (!coherent_drain(frame, next_byte)) stop_with_state(BENCH_UART_ERROR);
            stop_with_state(BENCH_COHERENT_READY);
        }
#endif
#endif
    }
#endif
}
