#include "head_battery.h"
#include "mcxa153_capture.h"
#include "observation_link.h"

#include "fsl_clock.h"
#include "fsl_lpuart.h"
#include "fsl_port.h"
#include "fsl_spc.h"

#if defined(HEAD_BENCH_ALIAS_DIAGNOSTIC) && !defined(HEAD_BENCH_DIAGNOSTICS)
#error "The alternate sample rate is for calibration captures only"
#endif

enum {
    CORE_HZ = 96000000,
    UART_BAUD = 115200,
    BENCH_SESSION = 1,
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
} bench_stats;

static bool setup_clock(void)
{
    const spc_active_mode_core_ldo_option_t ldo = {
        .CoreLDOVoltage = kSPC_CoreLDO_NormalVoltage,
        .CoreLDODriveStrength = kSPC_CoreLDO_NormalDriveStrength,
    };
    if (SPC_SetActiveModeCoreLDORegulatorConfig(SPC0, &ldo) != kStatus_Success) {
        return false;
    }
    FMU0->FCTRL = (FMU0->FCTRL & ~FMU_FCTRL_RWSC_MASK) | FMU_FCTRL_RWSC(2u);
    spc_sram_voltage_config_t sram = {
        .operateVoltage = kSPC_sramOperateAt1P1V,
        .requestVoltageUpdate = true,
    };
    SPC_SetSRAMOperateVoltage(SPC0, &sram);
    if (CLOCK_SetupFRO12MClocking() != kStatus_Success ||
        CLOCK_SetupFROHFClocking(CORE_HZ) != kStatus_Success) {
        return false;
    }
    CLOCK_SetClockDiv(kCLOCK_DivAHBCLK, 1u);
    CLOCK_AttachClk(kFRO_HF_to_MAIN_CLK);
    SystemCoreClock = CLOCK_GetCoreSysClkFreq();
    return SystemCoreClock == CORE_HZ;
}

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

static void stop_with_state(enum BenchState state)
{
    bench_stats.state = state;
    for (;;) {
        __WFI();
    }
}

#if !defined(HEAD_BENCH_DIAGNOSTICS)
static bool send_loss_frame(uint16_t sequence)
{
    uint8_t loss[HEAD_FRAME_SIZE];
    const BeaconObservation absent = {0};
    if (!observation_encode(&absent, BENCH_SESSION, sequence, 0u, loss)) {
        return false;
    }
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
}
#endif

#if !defined(HEAD_BENCH_DIRECT_3V3)
static void sample_battery(HeadBattery *battery)
{
    uint16_t counts = 0;
    const bool valid = mcxa153_capture_read_battery(&counts);
    const bool allowed = head_battery_update(battery, valid, counts);
    bench_stats.battery_mv = battery->estimated_mv;
    if (!allowed) {
        stop_with_state(valid ? BENCH_BATTERY_REJECTED : BENCH_BATTERY_READ_ERROR);
    }
}
#endif

int main(void)
{
    if (!setup_clock()) {
        stop_with_state(BENCH_CLOCK_ERROR);
    }
    if (!setup_uart()) {
        stop_with_state(BENCH_UART_ERROR);
    }
    SysTick->LOAD = SysTick_LOAD_RELOAD_Msk;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
#if !defined(HEAD_BENCH_DIRECT_3V3)
    enum { BATTERY_SETTLE_MS = 30, BATTERY_PERIOD_WINDOWS = 50 };
    const uint32_t settle_start = SysTick->VAL;
    while (((settle_start - SysTick->VAL) & SysTick_LOAD_RELOAD_Msk) < CORE_HZ / 1000u * BATTERY_SETTLE_MS) {
    }
    HeadBattery battery = {0};
    sample_battery(&battery);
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
#if defined(HEAD_BENCH_DIAGNOSTICS)
    enum { DIAGNOSTICS_PERIOD_WINDOWS = 8 };
    BeaconDiagnostics diagnostics;
    uint8_t frame[BEACON_DIAGNOSTIC_FRAME_SIZE];
#else
    HeadCaptureRecovery recovery = {0};
    uint8_t frame[HEAD_FRAME_SIZE];
#endif
    unsigned next_byte = sizeof frame;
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
                stop_with_state(BENCH_UART_ERROR);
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
                sample_battery(&battery);
                if (!mcxa153_capture_start()) {
                    stop_with_state(BENCH_CAPTURE_START_ERROR);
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
            const uint32_t elapsed_cycles = (window_end_cycles - SysTick->VAL) & SysTick_LOAD_RELOAD_Msk;
            const uint16_t age_ms = (uint16_t)(WINDOW_HALF_AGE_MS +
                (elapsed_cycles + CORE_CYCLES_PER_MS / 2u) / CORE_CYCLES_PER_MS);
            if (next_byte == sizeof frame &&
                observation_encode(&observation, BENCH_SESSION, recovery.sequence,
                                   age_ms, frame)) {
                next_byte = 0;
            } else {
                ++bench_stats.skipped_uart_frames;
            }
#endif
        }
        if (next_byte < sizeof frame && (LPUART_GetStatusFlags(LPUART0) & kLPUART_TxDataRegEmptyFlag) != 0u) {
            LPUART_WriteByte(LPUART0, frame[next_byte++]);
        }
    }
}
