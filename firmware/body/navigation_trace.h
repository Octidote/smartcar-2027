#ifndef SMARTCAR_NAVIGATION_TRACE_H
#define SMARTCAR_NAVIGATION_TRACE_H

#include <stdint.h>

enum {
    /* Retain the v6 wire format. The decoder uses the capacity in each dump.
     * 64 fewer records free 8448 bytes for the M33 stack and nested IRQs. */
    NAV_TRACE_CAPACITY = 896,
    NAV_TRACE_POST_SAMPLES = 80,
    NAV_TRACE_VERSION = 6,
};

enum NavigationTraceFlags {
    NAV_TRACE_PERMISSION = 1u << 0,
    NAV_TRACE_STOP_INPUT = 1u << 1,
    NAV_TRACE_HEALTHY = 1u << 2,
    NAV_TRACE_GATE_REQUEST = 1u << 3,
    NAV_TRACE_HEARTBEAT = 1u << 4,
    NAV_TRACE_HEAD_FRESH = 1u << 5,
    NAV_TRACE_REFERENCE_VALID = 1u << 6,
    NAV_TRACE_RANGED = 1u << 7,
    NAV_TRACE_ENCODER_VALID = 1u << 8,
    NAV_TRACE_HAS_FRAME = 1u << 9,
    NAV_TRACE_DETECTED = 1u << 10,
    NAV_TRACE_ESTIMATE_VALID = 1u << 11,
    NAV_TRACE_ESTIMATE_USED = 1u << 12,
    NAV_TRACE_FIELD_OVERSPEED = 1u << 13,
};

enum NavigationTraceTrigger {
    NAV_TRACE_NONE,
    NAV_TRACE_HOLD,
    NAV_TRACE_STOPPED,
    NAV_TRACE_FAULT,
    NAV_TRACE_MANUAL,
};

typedef struct {
    uint32_t index;
    uint32_t time_ms;
    uint32_t left_count;
    uint32_t right_count;
    float speed_mps;
    float yaw_rate_rad_s;
    float approach_cap_mps;
    float field_cap_mps;
    float left_speed_mps;
    float right_speed_mps;
    float left_target_mps;
    float right_target_mps;
    float left_effort;
    float right_effort;
    float x_m;
    float y_m;
    float heading_rad;
    float position_error_m;
    uint16_t head_sequence;
    uint16_t head_age_ms;
    uint16_t range_mm;
    int16_t bearing_cdeg;
    uint8_t mode;
    uint8_t wheel_fault;
    uint8_t odometry;
    uint8_t head_quality;
    uint16_t flags;
    uint16_t guard;
    float estimated_range_lower_m;
    float estimated_range_upper_m;
    uint32_t head_uart_errors;
    uint16_t head_rx_age_ms;
    uint8_t head_lock_frames;
    uint8_t reserved;
    float heading_error_rad;
    float x_error_m;
    float y_error_m;
    uint32_t head_bad_candidates;
    uint32_t head_rejected_frames;
    float head_to_body_now_rad;
    float steering_bias_rad;
} NavigationTraceSample;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t sample_bytes;
    uint32_t capacity;
    uint32_t session;
    uint32_t written;
    uint32_t trigger_index;
    uint32_t trigger;
    uint32_t frozen;
    uint32_t freeze_requested;
} NavigationTraceHeader;

typedef struct {
    NavigationTraceHeader header;
    NavigationTraceSample samples[NAV_TRACE_CAPACITY];
} NavigationTrace;

/* One writer in the control task. The debugger can request a manual freeze. */
void navigation_trace_reset(volatile NavigationTrace *trace, uint32_t session);
void navigation_trace_append(volatile NavigationTrace *trace, const NavigationTraceSample *sample);

#endif
