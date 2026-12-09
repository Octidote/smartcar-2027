#include "navigation_trace.h"

#include "mission.h"

#include <stddef.h>

#define NAV_TRACE_MAGIC UINT32_C(0x52544353) /* "SCTR" in target byte order */

#ifdef RT1186_REVERSE_TRACE
/* Keep the last powered samples and conserve the rest of the ring for coasting. */
enum { NAV_HOLD_POST_SAMPLES = NAV_TRACE_CAPACITY - 14 };
_Static_assert(NAV_HOLD_POST_SAMPLES + 4 <= NAV_TRACE_CAPACITY, "hold trace retains powered samples");
#else
enum { NAV_HOLD_POST_SAMPLES = NAV_TRACE_POST_SAMPLES };
#endif

_Static_assert(sizeof(NavigationTraceSample) == 132, "trace sample wire layout");
_Static_assert(offsetof(NavigationTraceSample, head_uart_errors) == 96, "head trace fields offset");
_Static_assert(offsetof(NavigationTraceSample, heading_error_rad) == 104, "odometry error fields offset");
_Static_assert(offsetof(NavigationTraceSample, head_bad_candidates) == 116, "frame rejection counters offset");
_Static_assert(offsetof(NavigationTraceSample, head_to_body_now_rad) == 124, "steering trace fields offset");
_Static_assert(sizeof(NavigationTraceHeader) == 36, "trace header wire layout");
_Static_assert(offsetof(NavigationTrace, samples) == 36, "trace sample offset");

void navigation_trace_reset(volatile NavigationTrace *trace, uint32_t session)
{
    /* Old slots are outside the valid window until they are written again. */
    trace->header = (NavigationTraceHeader){.magic = NAV_TRACE_MAGIC, .version = NAV_TRACE_VERSION,
        .sample_bytes = sizeof(NavigationTraceSample), .capacity = NAV_TRACE_CAPACITY, .session = session};
}

static uint32_t trigger_for(const NavigationTraceSample *sample, uint16_t previous_flags)
{
    if (sample->mode == BODY_STOPPED) {
        return NAV_TRACE_STOPPED;
    }
    if (sample->mode == BODY_FAULT) {
        return NAV_TRACE_FAULT;
    }
    if (sample->mode == BODY_HOLD && (previous_flags & NAV_TRACE_GATE_REQUEST) != 0u) {
        return NAV_TRACE_HOLD;
    }
    return NAV_TRACE_NONE;
}

void navigation_trace_append(volatile NavigationTrace *trace, const NavigationTraceSample *sample)
{
    volatile NavigationTraceHeader *header = &trace->header;
    if (header->frozen != 0u) {
        return;
    }
    const uint32_t written = header->written;
    const uint16_t previous = written == 0u ? 0u : trace->samples[(written - 1u) % NAV_TRACE_CAPACITY].flags;
    NavigationTraceSample record = *sample;
    record.index = written + 1u;
    trace->samples[written % NAV_TRACE_CAPACITY] = record;
    header->written = record.index;

    const bool manual = header->freeze_requested != 0u;
    if (header->trigger == NAV_TRACE_NONE) {
        const uint32_t trigger = manual ? NAV_TRACE_MANUAL : trigger_for(sample, previous);
        if (trigger != NAV_TRACE_NONE) {
            header->trigger_index = record.index;
            header->trigger = trigger;
        }
    }
    const uint32_t post_samples = header->trigger == NAV_TRACE_HOLD ? NAV_HOLD_POST_SAMPLES : NAV_TRACE_POST_SAMPLES;
    if (manual || record.index == UINT32_MAX || (header->trigger != NAV_TRACE_NONE &&
        record.index - header->trigger_index >= post_samples)) {
        header->freeze_requested = 0u;
        header->frozen = 1u;
    }
}
