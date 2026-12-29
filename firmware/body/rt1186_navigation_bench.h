#ifndef SMARTCAR_RT1186_NAVIGATION_BENCH_H
#define SMARTCAR_RT1186_NAVIGATION_BENCH_H

#include "navigation.h"
#include "navigation_trace.h"

extern volatile NavigationTrace rt1186_navigation_trace;

bool rt1186_navigation_bench_start(const WheelEncoders *encoders, const TimedImu *imu,
                                   uint32_t session, uint32_t now_ms);
void rt1186_navigation_bench_receive(const uint8_t frame[HEAD_FRAME_SIZE], uint32_t received_ms);
void rt1186_navigation_bench_link_error(void);
void rt1186_navigation_bench_note_bad_candidates(uint32_t bad_candidates);
/* Returns the watchdog heartbeat level and records the requested motor outputs in RAM. */
bool rt1186_navigation_bench_tick(const WheelEncoders *encoders, const TimedImu *imu,
                                  bool permit, bool stop, bool healthy, uint16_t guard, uint32_t now_ms);
#if defined(RT1186_POWERED_NAVIGATION)
#if defined(RT1186_INTERLOCK_C)
typedef enum { NAV_HEAD_WAIT, NAV_HEAD_LOCKED, NAV_HEAD_TRIPPED } NavHeadStatus;
void rt1186_navigation_bench_arm_link(void);
bool rt1186_navigation_bench_wheel_fault(void);
NavHeadStatus rt1186_navigation_bench_head_status(uint32_t now_ms);
#endif
bool rt1186_navigation_bench_gate_requested(void);
void rt1186_navigation_bench_effort(float output[WHEEL_COUNT]);
#endif

#endif
