#ifndef SMARTCAR_RT1186_HEAD_BENCH_H
#define SMARTCAR_RT1186_HEAD_BENCH_H

#include <stdbool.h>
#include <stdint.h>

/* SysTick and the UART share one preemption priority to publish whole frames. */
enum { RT1186_BENCH_IRQ_PRIORITY = 1, HEAD_BENCH_SESSION = 1 };

void rt1186_head_bench_init(volatile const uint32_t *time_ms);
bool rt1186_head_bench_tick(uint32_t now_ms);

#endif
