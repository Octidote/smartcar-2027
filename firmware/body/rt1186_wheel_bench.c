#include "rt1186_wheel_bench.h"

#include "params.h"

#include <math.h>

#include "fsl_clock.h"
#include "fsl_iomuxc.h"
#include "fsl_pwm.h"
#include "fsl_rgpio.h"

enum {
    LEFT_DIR_PIN = 6,
    RIGHT_DIR_PIN = 7,
    POWER_GOOD_PIN = 8,
    LEFT_PWM_PIN = 14,
    RIGHT_PWM_PIN = 15,
    PWM_HZ = 20000,
};

static volatile bool power_trip_latched;

void rt1186_wheel_bench_disconnect_pwm(void)
{
    IOMUXC_SetPinMux(IOMUXC_GPIO_EMC_B1_14_GPIO2_IO14, 0u);
    IOMUXC_SetPinMux(IOMUXC_GPIO_EMC_B1_15_GPIO2_IO15, 0u);
}

bool rt1186_wheel_bench_init(void)
{
    CLOCK_EnableClock(kCLOCK_Gpio2);
    const rgpio_pin_config_t low = {.pinDirection = kRGPIO_DigitalOutput, .outputLogic = 0u};
    const rgpio_pin_config_t input = {.pinDirection = kRGPIO_DigitalInput};
    RGPIO_PinInit(RGPIO2, LEFT_PWM_PIN, &low);
    RGPIO_PinInit(RGPIO2, RIGHT_PWM_PIN, &low);
    RGPIO_PinInit(RGPIO2, LEFT_DIR_PIN, &low);
    RGPIO_PinInit(RGPIO2, RIGHT_DIR_PIN, &low);
    RGPIO_PinInit(RGPIO2, POWER_GOOD_PIN, &input);
    IOMUXC_SetPinMux(IOMUXC_GPIO_EMC_B1_06_GPIO2_IO06, 0u);
    IOMUXC_SetPinMux(IOMUXC_GPIO_EMC_B1_07_GPIO2_IO07, 0u);
    IOMUXC_SetPinConfig(IOMUXC_GPIO_EMC_B1_08_GPIO2_IO08, 0u); /* Harness pull-down. */
    IOMUXC_SetPinMux(IOMUXC_GPIO_EMC_B1_08_GPIO2_IO08, 0u);
    rt1186_wheel_bench_disconnect_pwm();

    const uint32_t bus_hz = CLOCK_GetRootClockFreq(kCLOCK_Root_Bus_Wakeup);
    if (bus_hz < PWM_HZ * 100u) {
        return false;
    }
    pwm_config_t config;
    PWM_GetDefaultConfig(&config);
    config.enableWait = true;
    config.reloadLogic = kPWM_ReloadPwmFullCycle;
    if (PWM_Init(PWM4, kPWM_Module_1, &config) != kStatus_Success) {
        return false;
    }

    /* Fault and emergency stop drive the independent PCB1 hardware enable. */
    for (unsigned fault = 0; fault < PWM_SM_DISMAP_COUNT; ++fault) {
        PWM4->SM[kPWM_Module_1].DISMAP[fault] = 0u;
    }
    const pwm_signal_param_t channels[] = {
        {.pwmChannel = kPWM_PwmA, .level = kPWM_HighTrue, .pwmchannelenable = true},
        {.pwmChannel = kPWM_PwmB, .level = kPWM_HighTrue, .pwmchannelenable = true},
    };
    if (PWM_SetupPwm(PWM4, kPWM_Module_1, channels, 2u, kPWM_EdgeAligned, PWM_HZ, bus_hz) != kStatus_Success) {
        return false;
    }
    PWM_SetPwmLdok(PWM4, kPWM_Control_Module_1, true);
    PWM_StartTimer(PWM4, kPWM_Control_Module_1);
    return true;
}

bool rt1186_wheel_bench_power_good(void)
{
    const uint32_t mask = 1u << POWER_GOOD_PIN;
    return (RGPIO2->PDIR & mask) != 0u &&
           (RGPIO_GetPinsInterruptFlags(RGPIO2, kRGPIO_InterruptOutput0) & mask) == 0u && !power_trip_latched;
}

void rt1186_wheel_bench_arm_power_trip(void)
{
    const uint32_t mask = 1u << POWER_GOOD_PIN;
    RGPIO_ClearPinsInterruptFlags(RGPIO2, kRGPIO_InterruptOutput0, mask);
    NVIC_ClearPendingIRQ(GPIO2_0_IRQn);
    NVIC_SetPriority(GPIO2_0_IRQn, 0u);
    RGPIO_SetPinInterruptConfig(RGPIO2, POWER_GOOD_PIN, kRGPIO_InterruptOutput0, kRGPIO_InterruptFallingEdge);
    NVIC_EnableIRQ(GPIO2_0_IRQn);
}

bool rt1186_wheel_bench_ack_power_trip(void)
{
    const uint32_t mask = 1u << POWER_GOOD_PIN;
    if ((RGPIO_GetPinsInterruptFlags(RGPIO2, kRGPIO_InterruptOutput0) & mask) == 0u) {
        return false;
    }
    power_trip_latched = true;
    RGPIO_ClearPinsInterruptFlags(RGPIO2, kRGPIO_InterruptOutput0, mask);
    return true;
}

void rt1186_wheel_bench_set_direction(WheelBenchCommand command)
{
    RGPIO_PinWrite(RGPIO2, LEFT_DIR_PIN, command == WHEEL_BENCH_LEFT_DIR_HIGH);
    RGPIO_PinWrite(RGPIO2, RIGHT_DIR_PIN, command == WHEEL_BENCH_RIGHT_DIR_HIGH);
}

static bool connect_pwm_if_power_good(bool left, bool right)
{
    /* Serialize the mux writes with the trip ISR. A pending trip also
     * disconnects both pins as soon as interrupts are restored. */
    const uint32_t irq_state = DisableGlobalIRQ();
    const bool ready = rt1186_wheel_bench_power_good();
    if (ready && left) {
        IOMUXC_SetPinMux(IOMUXC_GPIO_EMC_B1_14_FLEXPWM4_PWM1_A, 0u);
    }
    if (ready && right) {
        IOMUXC_SetPinMux(IOMUXC_GPIO_EMC_B1_15_FLEXPWM4_PWM1_B, 0u);
    }
    EnableGlobalIRQ(irq_state);
    return ready && rt1186_wheel_bench_power_good();
}

bool rt1186_wheel_bench_start_pwm(WheelBenchCommand command)
{
    const bool left = command <= WHEEL_BENCH_LEFT_DIR_HIGH;
    PWM_SetPwmLdok(PWM4, kPWM_Control_Module_1, false);
    PWM_UpdatePwmDutycycle(PWM4, kPWM_Module_1, left ? kPWM_PwmA : kPWM_PwmB,
                           kPWM_EdgeAligned, WHEEL_JOG_DUTY_PERCENT);
    PWM_SetPwmLdok(PWM4, kPWM_Control_Module_1, true);
    return connect_pwm_if_power_good(left, !left);
}

void rt1186_wheel_bench_stop_pwm(void)
{
    rt1186_wheel_bench_disconnect_pwm();
    PWM_StopTimer(PWM4, kPWM_Control_Module_1);
}

#if defined(RT1186_WHEEL_LOOP_BENCH)
void rt1186_wheel_bench_set_forward(bool left_high, bool right_high)
{
    RGPIO_PinWrite(RGPIO2, LEFT_DIR_PIN, left_high);
    RGPIO_PinWrite(RGPIO2, RIGHT_DIR_PIN, right_high);
}

bool rt1186_wheel_bench_enable_both(void)
{
    return connect_pwm_if_power_good(true, true);
}
#endif

#if defined(RT1186_WHEEL_LOOP_BENCH) || defined(RT1186_POWERED_NAVIGATION)
bool rt1186_wheel_bench_set_effort(float left, float right)
{
    if (!(left >= 0.0f && left <= WHEEL_BENCH_DUTY_LIMIT &&
          right >= 0.0f && right <= WHEEL_BENCH_DUTY_LIMIT)) {
        return false;
    }
    const uint16_t left_duty = (uint16_t)(left * (float)UINT16_MAX);
    const uint16_t right_duty = (uint16_t)(right * (float)UINT16_MAX);
    PWM_SetPwmLdok(PWM4, kPWM_Control_Module_1, false);
    PWM_UpdatePwmDutycycleHighAccuracy(PWM4, kPWM_Module_1, kPWM_PwmA, kPWM_EdgeAligned, left_duty);
    PWM_UpdatePwmDutycycleHighAccuracy(PWM4, kPWM_Module_1, kPWM_PwmB, kPWM_EdgeAligned, right_duty);
    PWM_SetPwmLdok(PWM4, kPWM_Control_Module_1, true);
    return true;
}
#endif

#if defined(RT1186_POWERED_NAVIGATION)
void rt1186_wheel_bench_neutral_navigation(void)
{
    rt1186_wheel_bench_disconnect_pwm();
    (void)rt1186_wheel_bench_set_effort(0.0f, 0.0f);
}

bool rt1186_wheel_bench_update_navigation(float left, float right)
{
    if (!(fabsf(left) <= WHEEL_BENCH_DUTY_LIMIT && fabsf(right) <= WHEEL_BENCH_DUTY_LIMIT)) {
        rt1186_wheel_bench_neutral_navigation();
        return false;
    }
    const bool left_high = (left > 0.0f) == WHEEL_LOOP_LEFT_DIR_HIGH;
    const bool right_high = (right > 0.0f) == WHEEL_LOOP_RIGHT_DIR_HIGH;
    const uint32_t direction_levels = RGPIO2->PDOR;
    const bool switch_left = left != 0.0f && left_high != ((direction_levels & (1u << LEFT_DIR_PIN)) != 0u);
    const bool switch_right = right != 0.0f && right_high != ((direction_levels & (1u << RIGHT_DIR_PIN)) != 0u);
    if (switch_left || left == 0.0f) {
        IOMUXC_SetPinMux(IOMUXC_GPIO_EMC_B1_14_GPIO2_IO14, 0u);
    }
    if (switch_right || right == 0.0f) {
        IOMUXC_SetPinMux(IOMUXC_GPIO_EMC_B1_15_GPIO2_IO15, 0u);
    }
    /* Hold a changed channel at zero until the next 5 ms control tick. */
    if (switch_left) {
        RGPIO_PinWrite(RGPIO2, LEFT_DIR_PIN, left_high);
    }
    if (switch_right) {
        RGPIO_PinWrite(RGPIO2, RIGHT_DIR_PIN, right_high);
    }
    if (!rt1186_wheel_bench_set_effort(switch_left ? 0.0f : fabsf(left), switch_right ? 0.0f : fabsf(right))) {
        return false;
    }
    return connect_pwm_if_power_good(!switch_left && left != 0.0f, !switch_right && right != 0.0f);
}
#endif
