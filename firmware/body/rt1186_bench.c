#if defined(RT1186_SHADOW_INTERIOR_ARC) && (defined(RT1186_POWERED_WHEEL_BENCH) || defined(RT1186_POWERED_NAVIGATION) || defined(RT1186_IMU_CAPTURE))
#error "Interior steering comparison is observation-only"
#endif

#include "imu.h"
#include "params.h"
#include "rt1186_encoders.h"
#include "rt1186_head_bench.h"
#include "rt1186_navigation_bench.h"
#if defined(RT1186_POWERED_WHEEL_BENCH) || defined(RT1186_POWERED_NAVIGATION)
#include "rt1186_wheel_bench.h"
#endif
#if defined(RT1186_WHEEL_LOOP_BENCH)
#include "rt1186_wheel_loop_bench.h"
#endif

#include "board.h"
#include "fsl_clock.h"
#include "fsl_iomuxc.h"
#include "fsl_lpi2c.h"
#include "fsl_rgpio.h"

enum {
    RUN_REQ_PIN = 12, START_PIN = 15, HEARTBEAT_PIN = 16, ARMED_PIN = 17, /* RGPIO4 */
    FAULT_PIN = 6, SAFE_LOOP_PIN = 7,                                     /* RGPIO1 */
    I2C_BAUD = 100000,
    I2C_TIMEOUT_MS = 3,
    BENCH_PULSE_MS = 250,
    HEARTBEAT_MS = CTRL_TASK_US / 1000,
};

enum BenchState {
    BENCH_WAITING,
    BENCH_WAIT_START,
    BENCH_PULSE_ACTIVE,
    BENCH_FINISHED,
    BENCH_TRIPPED,
    BENCH_INIT_FAILED,
    BENCH_NAVIGATION,
#if defined(RT1186_POWERED_WHEEL_BENCH)
    BENCH_WHEEL_WAIT_START,
    BENCH_WHEEL_WAKE,
    BENCH_WHEEL_PWM,
#endif
};

enum BenchGuard {
    BENCH_FAULT = 1u << 0,
    BENCH_STOP_LOOP = 1u << 1,
    BENCH_NOT_ARMED = 1u << 2,
    BENCH_STALE_IMU = 1u << 3,
    BENCH_PERMISSION_WITHDRAWN = 1u << 4,
    BENCH_HEAD_LINK_LOST = 1u << 5,
#if defined(RT1186_POWERED_WHEEL_BENCH) || defined(RT1186_POWERED_NAVIGATION)
    BENCH_DRV_POWER_LOST = 1u << 6,
    BENCH_ENCODER_INVALID = 1u << 7,
    BENCH_START_TIMEOUT = 1u << 8,
#endif
#if defined(RT1186_WHEEL_LOOP_BENCH) || (defined(RT1186_INTERLOCK_C) && defined(RT1186_POWERED_NAVIGATION))
    BENCH_WHEEL_LOOP_FAULT = 1u << 9,
#endif
#if defined(RT1186_POWERED_NAVIGATION) || defined(RT1186_INTERLOCK_C)
    BENCH_NAV_OUTPUT_FAULT = 1u << 10,
#endif
};

/* Requests 1–3 are for logic probes, 4–7 jog a wheel, 8 is wheel PI, 9 is powered navigation. */
static volatile struct {
    uint32_t request;
    enum BenchState state;
    uint32_t time_ms;
    uint32_t sample_ms;
    uint32_t sample_count;
    uint32_t bus_errors;
    uint32_t rejected_requests;
    uint32_t guard;
    uint32_t trip_guard;
    uint32_t pulse_start_ms;
    uint32_t pulse_end_ms;
    ImuSample sample;
    WheelEncoders encoders;
    uint32_t encoder_phase_error_mask;
    uint32_t encoder_invalid_samples;
#if defined(RT1186_POWERED_WHEEL_BENCH)
    WheelBenchCommand wheel_command;
    uint32_t wheel_request_ms;
    uint32_t pwm_start_ms;
    WheelEncoders pwm_initial_encoders;
    WheelEncoders pwm_final_encoders;
#endif
#if defined(RT1186_POWERED_WHEEL_BENCH) || defined(RT1186_POWERED_NAVIGATION)
    bool power_good_tripped;
#endif
} rt1186_bench;

static volatile bool imu_healthy;
#if !defined(RT1186_POWERED_WHEEL_BENCH)
/* Dedicated RAM snapshot, independent of the frozen event trace. All writes
 * after initialization happen in SysTick; halt before reading the snapshot. */
volatile struct {
    uint32_t magic;
    uint32_t version;
    uint32_t core_hz;
    uint32_t counter_available;
    uint32_t measured_handlers;
    uint32_t measured_control_ticks;
    uint32_t max_handler_cycles;
    uint32_t max_control_cycles;
    uint32_t max_start_interval_cycles;
    uint32_t max_control_interval_cycles;
    uint32_t handler_overruns;
    uint32_t pending_systick_at_end;
} rt1186_navigation_timing;
_Static_assert(sizeof rt1186_navigation_timing == 48u, "navigation timing snapshot layout");

#if !defined(RT1186_IMU_CAPTURE)
static void setup_navigation_timing(void)
{
    rt1186_navigation_timing.magic = UINT32_C(0x4d49544e); /* NTIM */
    rt1186_navigation_timing.version = 1u;
    rt1186_navigation_timing.core_hz = SystemCoreClock;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    if ((DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) == 0u) {
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        const uint32_t start = DWT->CYCCNT;
        __NOP();
        __NOP();
        __NOP();
        rt1186_navigation_timing.counter_available = DWT->CYCCNT != start;
    }
}
#endif

static void record_navigation_timing(uint32_t start, bool control_tick, uint32_t control_cycles)
{
    static uint32_t last_start;
    static uint32_t last_control_start;
    const uint32_t cycles = DWT->CYCCNT - start;
    const bool pending = (SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) != 0u;
    if (rt1186_navigation_timing.measured_handlers != 0u) {
        const uint32_t interval = start - last_start;
        if (interval > rt1186_navigation_timing.max_start_interval_cycles) {
            rt1186_navigation_timing.max_start_interval_cycles = interval;
        }
    }
    last_start = start;
    ++rt1186_navigation_timing.measured_handlers;
    if (cycles > rt1186_navigation_timing.max_handler_cycles) {
        rt1186_navigation_timing.max_handler_cycles = cycles;
    }
    if (cycles >= rt1186_navigation_timing.core_hz / 1000u) {
        ++rt1186_navigation_timing.handler_overruns;
    }
    if (pending) {
        ++rt1186_navigation_timing.pending_systick_at_end;
    }
    if (control_tick) {
        if (rt1186_navigation_timing.measured_control_ticks != 0u) {
            const uint32_t interval = start - last_control_start;
            if (interval > rt1186_navigation_timing.max_control_interval_cycles) {
                rt1186_navigation_timing.max_control_interval_cycles = interval;
            }
        }
        last_control_start = start;
        ++rt1186_navigation_timing.measured_control_ticks;
        if (control_cycles > rt1186_navigation_timing.max_control_cycles) {
            rt1186_navigation_timing.max_control_cycles = control_cycles;
        }
    }
}
#endif
#if defined(RT1186_IMU_CAPTURE)
enum { IMU_CAPTURE_CAPACITY = 3500, IMU_CAPTURE_VERSION = 1 };
typedef struct {
    uint32_t time_ms;
    float gyro_rad_s[3];
    float accel_mps2[3];
    uint32_t saturated;
} BenchImuSample;

_Static_assert(sizeof(BenchImuSample) == 32, "IMU sample export layout");
volatile struct {
    uint32_t magic;
    uint32_t version;
    uint32_t capacity;
    uint32_t written;
    uint32_t frozen;
    uint32_t request;
    BenchImuSample samples[IMU_CAPTURE_CAPACITY];
} rt1186_imu_capture;

static void imu_capture_add(const ImuSample *sample, uint32_t now_ms)
{
    const uint32_t request = rt1186_imu_capture.request;
    if (request == 1u) {
        rt1186_imu_capture.written = 0u;
        rt1186_imu_capture.frozen = 0u;
        rt1186_imu_capture.request = 0u;
    } else if (request == 2u) {
        rt1186_imu_capture.frozen = 1u;
        rt1186_imu_capture.request = 0u;
    }
    uint32_t index = rt1186_imu_capture.written;
    if (rt1186_imu_capture.frozen == 0u && index < IMU_CAPTURE_CAPACITY) {
        const BenchImuSample record = {.time_ms = now_ms,
            .gyro_rad_s = {sample->gyro_rad_s[0], sample->gyro_rad_s[1], sample->gyro_rad_s[2]},
            .accel_mps2 = {sample->accel_mps2[0], sample->accel_mps2[1], sample->accel_mps2[2]},
            .saturated = sample->saturated ? 1u : 0u};
        rt1186_imu_capture.samples[index] = record;
        rt1186_imu_capture.written = ++index;
        if (index == IMU_CAPTURE_CAPACITY) rt1186_imu_capture.frozen = 1u;
    }
}
#endif
static bool heartbeat;
static bool start_high;
#if !defined(RT1186_POWERED_WHEEL_BENCH)
static bool require_head_link;
#endif
static uint32_t start_changed_ms;
static lpi2c_master_handle_t i2c_handle;
static volatile bool i2c_done;
static volatile status_t i2c_status;

#if defined(RT1186_POWERED_WHEEL_BENCH) || defined(RT1186_POWERED_NAVIGATION)
enum { WHEEL_START_TIMEOUT_MS = 5000 };
#if defined(RT1186_INTERLOCK_C)
/* Reserve a tick for the logic and sample boundaries. The >=3 ms requirement
 * is measured from the later nSLEEP rise on the actual bench, not from RUN_REQ. */
enum { WHEEL_DRIVER_WAKE_MS = 4 };
#else
enum { WHEEL_DRIVER_WAKE_MS = 3 };
#endif

void GPIO2_0_IRQHandler(void)
{
    if (rt1186_wheel_bench_ack_power_trip()) {
        RGPIO_PinWrite(RGPIO4, RUN_REQ_PIN, 0u);
        rt1186_wheel_bench_disconnect_pwm();
        rt1186_bench.power_good_tripped = true;
    }
    SDK_ISR_EXIT_BARRIER;
}

static bool motor_power_ready(void)
{
    return !rt1186_bench.power_good_tripped && rt1186_wheel_bench_power_good();
}

#if defined(RT1186_INTERLOCK_C)
bool rt1186_bench_interlock_ready(void)
{
    const uint32_t arm_start = (1u << ARMED_PIN) | (1u << START_PIN);
    const uint32_t fault_loop = (1u << FAULT_PIN) | (1u << SAFE_LOOP_PIN);
    return (RGPIO4->PDIR & arm_start) == arm_start && (RGPIO1->PDIR & fault_loop) == fault_loop &&
           motor_power_ready();
}

bool rt1186_bench_output_ready(void)
{
    return (RGPIO4->PDOR & (1u << RUN_REQ_PIN)) != 0u && rt1186_bench_interlock_ready();
}
#endif

#if defined(RT1186_POWERED_WHEEL_BENCH)
static uint32_t wheel_output_fault(void)
{
#if defined(RT1186_INTERLOCK_C)
    uint32_t cause = motor_power_ready() ? 0u : BENCH_DRV_POWER_LOST;
    const uint32_t aon = RGPIO1->PDIR;
    const uint32_t ad = RGPIO4->PDIR;
    cause |= (aon & (1u << FAULT_PIN)) ? 0u : BENCH_FAULT;
    cause |= (aon & (1u << SAFE_LOOP_PIN)) ? 0u : BENCH_STOP_LOOP;
    cause |= (ad & (1u << ARMED_PIN)) ? 0u : BENCH_NOT_ARMED;
    cause |= (ad & (1u << START_PIN)) ? 0u : BENCH_PERMISSION_WITHDRAWN;
    return cause != 0u ? cause : BENCH_NAV_OUTPUT_FAULT;
#else
    return BENCH_DRV_POWER_LOST;
#endif
}
#endif

static bool request_motor_gate(void)
{
    /* Every powered rising edge must be serialized with the power-trip ISR.
     * A trip pending during this short section clears RUN_REQ on IRQ restore. */
    const uint32_t irq_state = DisableGlobalIRQ();
#if defined(RT1186_INTERLOCK_C)
    const bool ready = rt1186_bench_interlock_ready();
#else
    const bool ready = motor_power_ready();
#endif
    RGPIO_PinWrite(RGPIO4, RUN_REQ_PIN, (uint8_t)ready);
    EnableGlobalIRQ(irq_state);
#if defined(RT1186_INTERLOCK_C)
    if (!ready || !rt1186_bench_interlock_ready()) {
        RGPIO_PinWrite(RGPIO4, RUN_REQ_PIN, 0u);
        rt1186_wheel_bench_disconnect_pwm();
        return false;
    }
    return true;
#else
    return ready && motor_power_ready();
#endif
}
#endif

#if defined(RT1186_POWERED_NAVIGATION)
enum { NAV_ACTIVE_LIMIT_MS = 10000 };
static bool nav_permission_seen;
static uint32_t nav_permission_ms;
static bool nav_gate_high;
static uint32_t nav_trip_guard;
static uint32_t nav_wake_ms;

static void nav_neutral(void)
{
    RGPIO_PinWrite(RGPIO4, RUN_REQ_PIN, 0u);
    rt1186_wheel_bench_neutral_navigation();
    nav_gate_high = false;
}

static void nav_apply_effort(uint32_t now)
{
    if (!rt1186_navigation_bench_gate_requested() || !motor_power_ready()) {
        nav_neutral();
        return;
    }
    if (!nav_gate_high) {
        nav_gate_high = request_motor_gate();
#if defined(RT1186_INTERLOCK_C)
        if (!nav_gate_high) {
            nav_trip_guard = motor_power_ready() ? BENCH_NAV_OUTPUT_FAULT : BENCH_DRV_POWER_LOST;
            nav_neutral();
            return;
        }
        rt1186_navigation_bench_arm_link();
#endif
        nav_wake_ms = now;
    } else if (now - nav_wake_ms >= WHEEL_DRIVER_WAKE_MS) {
        float effort[WHEEL_COUNT];
        rt1186_navigation_bench_effort(effort);
        if (!rt1186_wheel_bench_update_navigation(effort[WHEEL_LEFT], effort[WHEEL_RIGHT])) {
            nav_trip_guard = motor_power_ready() ? BENCH_NAV_OUTPUT_FAULT : BENCH_DRV_POWER_LOST;
            nav_neutral();
        }
    }
}
#endif

#if defined(RT1186_POWERED_WHEEL_BENCH)
#if defined(RT1186_WHEEL_LOOP_BENCH)
static void set_loop_gate(void *context, bool enabled)
{
    (void)context;
    if (enabled) {
        (void)request_motor_gate();
    } else {
        RGPIO_PinWrite(RGPIO4, RUN_REQ_PIN, 0u);
    }
}
#endif

static void stop_wheel(uint32_t guard, uint32_t now)
{
    RGPIO_PinWrite(RGPIO4, RUN_REQ_PIN, 0u);
    rt1186_wheel_bench_stop_pwm();
    if (!motor_power_ready()) {
        guard |= BENCH_DRV_POWER_LOST;
    }
#if defined(RT1186_WHEEL_LOOP_BENCH)
    if (rt1186_bench.wheel_command == WHEEL_BENCH_CLOSED_LOOP) {
        rt1186_wheel_loop_finish(guard, now);
    }
#endif
    rt1186_bench.pwm_final_encoders = rt1186_bench.encoders;
    rt1186_bench.trip_guard = guard;
    rt1186_bench.pulse_end_ms = now;
    rt1186_bench.state = guard == 0u ? BENCH_FINISHED : BENCH_TRIPPED;
}

static void wheel_tick(uint32_t guard, bool start, uint32_t now)
{
    const enum BenchState state = rt1186_bench.state;
    uint32_t duration_ms = WHEEL_JOG_PULSE_MS;
#if defined(RT1186_WHEEL_LOOP_BENCH)
    const bool closed_loop = rt1186_bench.wheel_command == WHEEL_BENCH_CLOSED_LOOP;
    if (closed_loop) {
        duration_ms = WHEEL_BENCH_LOOP_LIMIT_MS;
    }
#endif
    if (!motor_power_ready()) {
        guard |= BENCH_DRV_POWER_LOST;
    }
    if (!rt1186_bench.encoders.valid || now - rt1186_bench.encoders.time_ms >= HEARTBEAT_MS) {
        guard |= BENCH_ENCODER_INVALID;
    }
    if ((state == BENCH_WHEEL_WAKE || state == BENCH_WHEEL_PWM) && !start) {
        guard |= BENCH_PERMISSION_WITHDRAWN;
    }
    if (state == BENCH_WHEEL_WAIT_START && now - rt1186_bench.wheel_request_ms >= WHEEL_START_TIMEOUT_MS) {
        guard |= BENCH_START_TIMEOUT;
    }
#if defined(RT1186_INTERLOCK_C)
    if ((state == BENCH_WHEEL_WAKE || state == BENCH_WHEEL_PWM) &&
        (RGPIO4->PDOR & (1u << RUN_REQ_PIN)) == 0u) {
        guard |= BENCH_NAV_OUTPUT_FAULT;
    }
#endif
    rt1186_bench.guard = guard;

    switch (state) {
    case BENCH_WHEEL_WAIT_START:
    case BENCH_WHEEL_WAKE:
    case BENCH_WHEEL_PWM:
        if (guard != 0u) {
            stop_wheel(guard, now);
        } else if (state == BENCH_WHEEL_WAIT_START && start && now - start_changed_ms >= START_STABLE_MS) {
#if defined(RT1186_WHEEL_LOOP_BENCH)
            const WheelEncoders baseline = rt1186_bench.encoders;
            if (closed_loop && !rt1186_wheel_loop_prepare(&baseline, now, set_loop_gate)) {
                stop_wheel(BENCH_WHEEL_LOOP_FAULT, now);
                break;
            }
#endif
            rt1186_bench.pulse_start_ms = now;
            rt1186_bench.state = BENCH_WHEEL_WAKE;
            if (!request_motor_gate()) {
                stop_wheel(wheel_output_fault(), now);
            }
        } else if (state == BENCH_WHEEL_WAKE && now - rt1186_bench.pulse_start_ms >= WHEEL_DRIVER_WAKE_MS) {
            rt1186_bench.pwm_initial_encoders = rt1186_bench.encoders;
            bool pwm_ready;
#if defined(RT1186_WHEEL_LOOP_BENCH)
            if (closed_loop) {
                pwm_ready = rt1186_wheel_bench_enable_both();
            } else
#endif
            {
                pwm_ready = rt1186_wheel_bench_start_pwm(rt1186_bench.wheel_command);
            }
            if (!pwm_ready) {
                stop_wheel(wheel_output_fault(), now);
                break;
            }
            rt1186_bench.pwm_start_ms = now;
            rt1186_bench.state = BENCH_WHEEL_PWM;
        } else if (state == BENCH_WHEEL_PWM && now - rt1186_bench.pwm_start_ms >= duration_ms) {
            stop_wheel(0u, now);
        }
#if defined(RT1186_WHEEL_LOOP_BENCH)
        else if (state == BENCH_WHEEL_PWM && closed_loop && now % HEARTBEAT_MS == 0u) {
            const WheelEncoders encoders = rt1186_bench.encoders;
            const bool tracked = rt1186_wheel_loop_tick(&encoders, now);
            if (!motor_power_ready()) {
                stop_wheel(BENCH_DRV_POWER_LOST, now);
            } else if (!tracked) {
                stop_wheel(BENCH_WHEEL_LOOP_FAULT, now);
            }
        }
#endif
        break;
    default:
        break;
    }

    const uint32_t request = rt1186_bench.request;
    if (request != 0u) {
        const bool jog = request >= WHEEL_BENCH_LEFT_DIR_LOW && request <= WHEEL_BENCH_RIGHT_DIR_HIGH;
        bool supported = jog;
#if defined(RT1186_WHEEL_LOOP_BENCH)
        supported = supported || request == WHEEL_BENCH_CLOSED_LOOP;
#endif
        if (state == BENCH_WAITING && guard == 0u && !start && now - start_changed_ms >= START_STABLE_MS &&
            supported) {
            rt1186_wheel_bench_arm_power_trip();
            rt1186_bench.wheel_command = (WheelBenchCommand)request;
            if (jog) {
                rt1186_wheel_bench_set_direction(rt1186_bench.wheel_command);
            }
            rt1186_bench.wheel_request_ms = now;
            rt1186_bench.state = BENCH_WHEEL_WAIT_START;
        } else {
            ++rt1186_bench.rejected_requests;
        }
        rt1186_bench.request = 0u;
    }
}
#elif !defined(RT1186_POWERED_NAVIGATION) && !defined(RT1186_SHADOW_INTERIOR_ARC)
static void stop_pulse(enum BenchState state, uint32_t now)
{
    RGPIO_PinWrite(RGPIO4, RUN_REQ_PIN, 0u);
    rt1186_bench.pulse_end_ms = now;
    rt1186_bench.state = state;
}
#endif

void SysTick_Handler(void)
{
#if !defined(RT1186_POWERED_WHEEL_BENCH)
    const uint32_t handler_start = DWT->CYCCNT;
#endif
    const uint32_t now = ++rt1186_bench.time_ms;
#if defined(RT1186_IMU_CAPTURE)
    RGPIO_PinWrite(RGPIO4, RUN_REQ_PIN, 0u);
    if (rt1186_bench.request != 0u) {
        ++rt1186_bench.rejected_requests;
        rt1186_bench.request = 0u;
    }
    return;
#endif
    const bool control_tick = now % HEARTBEAT_MS == 0u;
#if !defined(RT1186_POWERED_WHEEL_BENCH)
    const bool head_locked = rt1186_head_bench_tick(now);
#endif
    if (control_tick) {
        uint32_t phase_errors;
        rt1186_bench.encoders = rt1186_encoders_sample(now, &phase_errors);
        rt1186_bench.encoder_phase_error_mask = phase_errors;
        if (phase_errors != 0u) {
            ++rt1186_bench.encoder_invalid_samples;
        }
    }
    const uint32_t ad = RGPIO4->PDIR;
    const uint32_t aon = RGPIO1->PDIR;
    const bool start = (ad & (1u << START_PIN)) != 0u;
    if (start != start_high) {
        start_high = start;
        start_changed_ms = now;
    }

    uint32_t guard = 0;
    if ((aon & (1u << FAULT_PIN)) == 0u) {
        guard |= BENCH_FAULT;
    }
    if ((aon & (1u << SAFE_LOOP_PIN)) == 0u) {
        guard |= BENCH_STOP_LOOP;
    }
    if ((ad & (1u << ARMED_PIN)) == 0u) {
        guard |= BENCH_NOT_ARMED;
    }
    if (!imu_healthy || now - rt1186_bench.sample_ms > ODOM_IMU_MAX_AGE_MS) {
        guard |= BENCH_STALE_IMU;
    }
#if defined(RT1186_POWERED_WHEEL_BENCH)
    wheel_tick(guard, start, now);
#else
    if (require_head_link && !head_locked) {
        guard |= BENCH_HEAD_LINK_LOST;
    }
    rt1186_bench.guard = guard;
    if (rt1186_bench.state == BENCH_NAVIGATION) {
#if defined(RT1186_POWERED_NAVIGATION)
        if (!nav_permission_seen && start && now - start_changed_ms >= START_STABLE_MS) {
            nav_permission_seen = true;
            nav_permission_ms = now;
        }
        guard |= nav_trip_guard;
#if defined(RT1186_INTERLOCK_C)
        if (nav_gate_high && (RGPIO4->PDOR & (1u << RUN_REQ_PIN)) == 0u) {
            guard |= BENCH_NAV_OUTPUT_FAULT;
        }
        const NavHeadStatus head = rt1186_navigation_bench_head_status(now);
        if (head == NAV_HEAD_TRIPPED) {
            guard |= BENCH_HEAD_LINK_LOST;
        } else if (head == NAV_HEAD_WAIT && nav_gate_high) {
            /* A new lamp can be acquired, but never coast on the old PWM. */
            nav_neutral();
        }
#endif
        if (!motor_power_ready()) {
            guard |= BENCH_DRV_POWER_LOST;
        }
        if (!rt1186_bench.encoders.valid) {
            guard |= BENCH_ENCODER_INVALID;
        }
        if (nav_permission_seen && !start) {
            guard |= BENCH_PERMISSION_WITHDRAWN;
        }
        if (!nav_permission_seen && now - rt1186_bench.pulse_start_ms >= WHEEL_START_TIMEOUT_MS) {
            guard |= BENCH_START_TIMEOUT;
        }
        const bool timed_stop = nav_permission_seen && now - nav_permission_ms >= NAV_ACTIVE_LIMIT_MS;
        const bool stop = timed_stop || (guard & (BENCH_STOP_LOOP | BENCH_PERMISSION_WITHDRAWN | BENCH_START_TIMEOUT)) != 0u;
        rt1186_bench.guard = guard;
        if (timed_stop) {
            nav_neutral();
        }
        if (guard != 0u) {
            if (rt1186_bench.trip_guard == 0u) {
                rt1186_bench.trip_guard = guard;
            }
            nav_trip_guard |= guard;
            nav_neutral();
        }
#else
        /* Shadow mode never asserts the physical request or emits motor setpoints. */
        RGPIO_PinWrite(RGPIO4, RUN_REQ_PIN, 0u);
        const bool stop = (guard & BENCH_STOP_LOOP) != 0u;
#endif
        if (rt1186_bench.request != 0u) {
            ++rt1186_bench.rejected_requests;
            rt1186_bench.request = 0u;
        }
        uint32_t control_cycles = 0u;
        if (control_tick) {
            const uint32_t control_start = DWT->CYCCNT;
            const WheelEncoders encoders = rt1186_bench.encoders;
            const TimedImu imu = {.imu = rt1186_bench.sample, .time_ms = rt1186_bench.sample_ms};
            const bool level = rt1186_navigation_bench_tick(&encoders, &imu, start,
                stop, guard == 0u, (uint16_t)guard, now);
            RGPIO_PinWrite(RGPIO4, HEARTBEAT_PIN, (uint8_t)level);
#if defined(RT1186_POWERED_NAVIGATION)
            if (!stop && guard == 0u) {
#if defined(RT1186_INTERLOCK_C)
                if (rt1186_navigation_bench_wheel_fault()) {
                    /* wheel_fault is already in this tick's trace. Mirror it in
                     * the persistent bench guard before applying any output. */
                    nav_trip_guard |= BENCH_WHEEL_LOOP_FAULT;
                    rt1186_bench.guard = nav_trip_guard;
                    if (rt1186_bench.trip_guard == 0u) {
                        rt1186_bench.trip_guard = nav_trip_guard;
                    }
                    nav_neutral();
                } else if (head == NAV_HEAD_LOCKED) {
                    nav_apply_effort(now);
                }
#else
                nav_apply_effort(now);
#endif
            }
#endif
            control_cycles = DWT->CYCCNT - control_start;
        }
        if (rt1186_navigation_timing.counter_available) {
            record_navigation_timing(handler_start, control_tick, control_cycles);
        }
        return;
    }

#if defined(RT1186_SHADOW_INTERIOR_ARC)
    /* No pulse-test path in the two steering comparison images. */
    RGPIO_PinWrite(RGPIO4, RUN_REQ_PIN, 0u);
#elif !defined(RT1186_POWERED_NAVIGATION)
    if (rt1186_bench.state == BENCH_PULSE_ACTIVE) {
        if (!start) {
            guard |= BENCH_PERMISSION_WITHDRAWN;
        }
        if (guard != 0u) {
            rt1186_bench.trip_guard = guard;
            stop_pulse(BENCH_TRIPPED, now);
        } else if (now - rt1186_bench.pulse_start_ms >= BENCH_PULSE_MS) {
            stop_pulse(BENCH_FINISHED, now);
        }
    } else if (rt1186_bench.state == BENCH_WAIT_START) {
        if (guard != 0u) {
            rt1186_bench.trip_guard = guard;
            stop_pulse(BENCH_TRIPPED, now);
        } else if (start && now - start_changed_ms >= START_STABLE_MS) {
            rt1186_bench.pulse_start_ms = now;
            rt1186_bench.state = BENCH_PULSE_ACTIVE;
            RGPIO_PinWrite(RGPIO4, RUN_REQ_PIN, 1u);
        }
    }
#endif

#if defined(RT1186_POWERED_NAVIGATION)
    const uint32_t nav_request = 9u;
#else
    const uint32_t nav_request = 3u;
#endif
    if (rt1186_bench.request != 0u && (rt1186_bench.request != nav_request || control_tick)) {
        const uint32_t request = rt1186_bench.request;
        const bool ready = rt1186_bench.state == BENCH_WAITING && guard == 0u && !start &&
                           now - start_changed_ms >= START_STABLE_MS;
        if (ready && request == nav_request) {
            const WheelEncoders encoders = rt1186_bench.encoders;
            const TimedImu imu = {.imu = rt1186_bench.sample, .time_ms = rt1186_bench.sample_ms};
#if defined(RT1186_POWERED_NAVIGATION)
            rt1186_wheel_bench_arm_power_trip();
            const bool can_start = motor_power_ready();
#else
            const bool can_start = true;
#endif
            if (can_start && rt1186_navigation_bench_start(&encoders, &imu, HEAD_BENCH_SESSION, now)) {
                RGPIO_PinWrite(RGPIO4, HEARTBEAT_PIN, 0u);
                rt1186_bench.pulse_start_ms = now;
                rt1186_bench.state = BENCH_NAVIGATION;
            } else {
                ++rt1186_bench.rejected_requests;
            }
#if !defined(RT1186_POWERED_NAVIGATION) && !defined(RT1186_SHADOW_INTERIOR_ARC)
        } else if (ready && (request == 1u || (request == 2u && head_locked))) {
            require_head_link = request == 2u;
            rt1186_bench.state = BENCH_WAIT_START;
#endif
        } else {
            ++rt1186_bench.rejected_requests;
        }
        rt1186_bench.request = 0u;
    }
#endif

    /* A real CPU halt stops this output, exercising the PCB1 watchdog. */
    if (rt1186_bench.state != BENCH_TRIPPED && rt1186_bench.state != BENCH_INIT_FAILED &&
        rt1186_bench.state != BENCH_NAVIGATION && control_tick) {
        heartbeat = !heartbeat;
        RGPIO_PinWrite(RGPIO4, HEARTBEAT_PIN, (uint8_t)heartbeat);
    }
}

static void i2c_complete(LPI2C_Type *base, lpi2c_master_handle_t *handle, status_t status, void *user)
{
    (void)base;
    (void)handle;
    (void)user;
    i2c_status = status;
    i2c_done = true;
}

static bool i2c_transfer(uint8_t address, uint8_t reg, lpi2c_direction_t direction,
                         uint8_t *bytes, size_t size)
{
    lpi2c_master_transfer_t transfer = {
        .slaveAddress = address, .direction = direction, .subaddress = reg,
        .subaddressSize = 1u, .data = bytes, .dataSize = size,
    };
    i2c_done = false;
    const uint32_t since = rt1186_bench.time_ms;
    if (LPI2C_MasterTransferNonBlocking(LPI2C3, &i2c_handle, &transfer) != kStatus_Success) {
        return false;
    }
    while (!i2c_done) {
        if (rt1186_bench.time_ms - since >= I2C_TIMEOUT_MS) {
            /* The driver no longer has access to the caller's buffer on return. */
            uint32_t irq_state = DisableGlobalIRQ();
            LPI2C_MasterTransferAbort(LPI2C3, &i2c_handle);
            EnableGlobalIRQ(irq_state);
            return false;
        }
    }
    return i2c_status == kStatus_Success;
}

static bool i2c_read(void *context, uint8_t address, uint8_t reg, uint8_t *bytes, size_t size)
{
    (void)context;
    return i2c_transfer(address, reg, kLPI2C_Read, bytes, size);
}

static bool i2c_write(void *context, uint8_t address, uint8_t reg, uint8_t value)
{
    (void)context;
    return i2c_transfer(address, reg, kLPI2C_Write, &value, 1u);
}

static void delay_ms(void *context, uint32_t ms)
{
    (void)context;
    const uint32_t since = rt1186_bench.time_ms;
    while (rt1186_bench.time_ms - since < ms) {
        __WFI();
    }
}

static void setup_gpio(void)
{
    CLOCK_EnableClock(kCLOCK_Iomuxc1);
    CLOCK_EnableClock(kCLOCK_Iomuxc2);
    CLOCK_EnableClock(kCLOCK_Gpio1);
    CLOCK_EnableClock(kCLOCK_Gpio4);
    const rgpio_pin_config_t out_low = {.pinDirection = kRGPIO_DigitalOutput, .outputLogic = 0u};
    const rgpio_pin_config_t input = {.pinDirection = kRGPIO_DigitalInput};
    RGPIO_PinInit(RGPIO4, RUN_REQ_PIN, &out_low);
    RGPIO_PinInit(RGPIO4, HEARTBEAT_PIN, &out_low);
    RGPIO_PinInit(RGPIO4, START_PIN, &input);
    RGPIO_PinInit(RGPIO4, ARMED_PIN, &input);
    RGPIO_PinInit(RGPIO1, FAULT_PIN, &input);
    RGPIO_PinInit(RGPIO1, SAFE_LOOP_PIN, &input);
    IOMUXC_SetPinMux(IOMUXC_GPIO_AD_12_GPIO4_IO12, 0u);
    IOMUXC_SetPinMux(IOMUXC_GPIO_AD_16_GPIO4_IO16, 0u);
    IOMUXC_SetPinMux(IOMUXC_GPIO_AD_15_GPIO4_IO15, 0u);
    IOMUXC_SetPinMux(IOMUXC_GPIO_AD_17_GPIO4_IO17, 0u);
    IOMUXC_SetPinMux(IOMUXC_GPIO_AON_06_GPIO1_IO06, 0u);
    IOMUXC_SetPinMux(IOMUXC_GPIO_AON_07_GPIO1_IO07, 0u);
}

static void setup_i2c(uint32_t root_hz)
{
    IOMUXC_SetPinConfig(IOMUXC_GPIO_AD_18_LPI2C3_SCL, IOMUXC_SW_PAD_CTL_PAD_ODE_MASK);
    IOMUXC_SetPinConfig(IOMUXC_GPIO_AD_19_LPI2C3_SDA, IOMUXC_SW_PAD_CTL_PAD_ODE_MASK);
    IOMUXC_SetPinMux(IOMUXC_GPIO_AD_18_LPI2C3_SCL, 1u);
    IOMUXC_SetPinMux(IOMUXC_GPIO_AD_19_LPI2C3_SDA, 1u);
    lpi2c_master_config_t config;
    LPI2C_MasterGetDefaultConfig(&config);
    config.baudRate_Hz = I2C_BAUD;
    config.pinLowTimeout_ns = 2000000u;
    LPI2C_MasterInit(LPI2C3, &config, root_hz);
    NVIC_SetPriority(LPI2C3_IRQn, 2u);
    LPI2C_MasterTransferCreateHandle(LPI2C3, &i2c_handle, i2c_complete, NULL);
}

int main(void)
{
    BOARD_CommonSetting();
    BOARD_ConfigMPU();
    BOARD_InitBootClocks();
    setup_gpio();
#if defined(RT1186_IMU_CAPTURE)
    rt1186_imu_capture.magic = UINT32_C(0x554d4953);
    rt1186_imu_capture.version = IMU_CAPTURE_VERSION;
    rt1186_imu_capture.capacity = IMU_CAPTURE_CAPACITY;
    rt1186_imu_capture.frozen = 1u;
#endif
#if defined(RT1186_POWERED_WHEEL_BENCH) || defined(RT1186_POWERED_NAVIGATION)
    if (!rt1186_wheel_bench_init()) {
        rt1186_bench.state = BENCH_INIT_FAILED;
        for (;;) {
            __WFI();
        }
    }
#endif
    const uint32_t root_hz = CLOCK_GetRootClockFreq(kCLOCK_Root_Lpi2c0304);
    const ImuBus bus = {.read = i2c_read, .write = i2c_write, .delay_ms = delay_ms};
#if !defined(RT1186_POWERED_WHEEL_BENCH) && !defined(RT1186_IMU_CAPTURE)
    setup_navigation_timing();
#endif
    if (root_hz >= I2C_BAUD * 8u && rt1186_encoders_init() && SysTick_Config(SystemCoreClock / 1000u) == 0u) {
        NVIC_SetPriority(SysTick_IRQn, RT1186_BENCH_IRQ_PRIORITY);
#if !defined(RT1186_POWERED_WHEEL_BENCH)
        rt1186_head_bench_init(&rt1186_bench.time_ms);
#endif
        setup_i2c(root_hz);
        if (imu_configure(&bus)) {
            for (;;) {
                ImuSample sample;
                const ImuReadResult result = imu_read_sample(&bus, &sample);
                if (result == IMU_SAMPLE) {
                    const uint32_t irq_state = DisableGlobalIRQ();
                    rt1186_bench.sample = sample;
                    rt1186_bench.sample_ms = rt1186_bench.time_ms;
                    ++rt1186_bench.sample_count;
                    imu_healthy = !sample.saturated;
                    EnableGlobalIRQ(irq_state);
#if defined(RT1186_IMU_CAPTURE)
                    imu_capture_add(&sample, rt1186_bench.sample_ms);
#endif
                } else if (result == IMU_BUS_ERROR) {
                    imu_healthy = false;
                    ++rt1186_bench.bus_errors;
                }
                delay_ms(NULL, 1u);
            }
        }
    }
    rt1186_bench.state = BENCH_INIT_FAILED;
    for (;;) {
        __WFI();
    }
}
