#ifndef SILICON_NRF_SHADOW_WATCH_H
#define SILICON_NRF_SHADOW_WATCH_H

#include "nrf_shadow.h"

/* Stationary, aligned optical axis. This parallel copy of the task logic
 * has no encoder, IMU, wheel controller, gate pin or physical output. */
enum {
    WATCH_VERSION = 1,
    WATCH_SLOTS = SHADOW_BURST == 250 ? 256 : 2200,
    WATCH_STOP_AGE = SHADOW_TAIL - SHADOW_PERIOD,
    WATCH_HEART_RAM = 128u
};

typedef struct {
    uint32_t time_ms;
    float speed_mps, yaw_rad_s;
    uint16_t sequence, rx_age;
    uint8_t mode, flags, lock, reserved;
} WatchTick;

typedef struct {
    uint32_t magic, version, session, physical;
    uint32_t start_ms, first_ms, origin_ms, latest_ms;
    uint32_t end_ms, reason, packets, ticks;
    uint32_t wire_check, tick_check, gaps, stop_ms;
    WatchTick tick[WATCH_SLOTS];
} WatchReport;

extern volatile WatchReport shadow_watch;
void watch_begin(uint32_t now);
void watch_close(uint32_t reason, uint32_t now);
void watch_gap(void);
bool watch_packet(const uint8_t *frame, uint32_t arrival);
bool watch_start(uint32_t now);
bool watch_step(uint32_t now);
bool watch_stopped(void);

#endif
