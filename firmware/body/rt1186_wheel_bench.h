#ifndef SMARTCAR_RT1186_WHEEL_BENCH_H
#define SMARTCAR_RT1186_WHEEL_BENCH_H

#include <stdbool.h>

typedef enum {
    WHEEL_BENCH_LEFT_DIR_LOW = 4,
    WHEEL_BENCH_LEFT_DIR_HIGH,
    WHEEL_BENCH_RIGHT_DIR_LOW,
    WHEEL_BENCH_RIGHT_DIR_HIGH,
#if defined(RT1186_WHEEL_LOOP_BENCH)
    WHEEL_BENCH_CLOSED_LOOP,
#endif
} WheelBenchCommand;

#if defined(RT1186_INTERLOCK_C)
/* Live inputs at the edge, in addition to the periodic guard and hardware interlock. */
bool rt1186_bench_interlock_ready(void);
bool rt1186_bench_output_ready(void);
#endif

bool rt1186_wheel_bench_init(void);
bool rt1186_wheel_bench_power_good(void);
void rt1186_wheel_bench_arm_power_trip(void);
bool rt1186_wheel_bench_ack_power_trip(void);
void rt1186_wheel_bench_disconnect_pwm(void);
void rt1186_wheel_bench_set_direction(WheelBenchCommand command);
bool rt1186_wheel_bench_start_pwm(WheelBenchCommand command);
void rt1186_wheel_bench_stop_pwm(void);
#if defined(RT1186_WHEEL_LOOP_BENCH)
void rt1186_wheel_bench_set_forward(bool left_high, bool right_high);
bool rt1186_wheel_bench_enable_both(void);
#endif
#if defined(RT1186_WHEEL_LOOP_BENCH) || defined(RT1186_POWERED_NAVIGATION)
bool rt1186_wheel_bench_set_effort(float left, float right);
#endif
#if defined(RT1186_POWERED_NAVIGATION)
bool rt1186_wheel_bench_update_navigation(float left, float right);
void rt1186_wheel_bench_neutral_navigation(void);
#endif

#endif
