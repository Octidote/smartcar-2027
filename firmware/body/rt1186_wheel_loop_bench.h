#ifndef SMARTCAR_RT1186_WHEEL_LOOP_BENCH_H
#define SMARTCAR_RT1186_WHEEL_LOOP_BENCH_H

#include "wheel_drive.h"

bool rt1186_wheel_loop_prepare(const WheelEncoders *baseline, uint32_t now_ms,
                              void (*set_gate)(void *context, bool enabled));
bool rt1186_wheel_loop_tick(const WheelEncoders *encoders, uint32_t now_ms);
void rt1186_wheel_loop_finish(uint32_t guard, uint32_t now_ms);

#endif
