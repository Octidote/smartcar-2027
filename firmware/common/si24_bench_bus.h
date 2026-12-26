#ifndef SMARTCAR_SI24_BENCH_BUS_H
#define SMARTCAR_SI24_BENCH_BUS_H

#include "si24_link.h"

#ifdef RADIO_NRF24L01
#ifndef SI24_BENCH_CHANNEL
#error "Choose an explicit bench channel for both ends"
#endif
enum { RADIO_BENCH_SESSION = 0x3146524e, NRF_WINDOWS = 2500 }; /* NRF1 */
#else
enum { RADIO_BENCH_SESSION = 1 };
#endif

/* Bench only. Caller owns free-running core-clock SysTick with reload 0xffffff.
 * Call the millis callback at least once per counter period, from one task. */
bool si24_bench_open(Si24Link *link);

#endif
