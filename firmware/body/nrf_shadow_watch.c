/* Independent fixed-reference record through the last received light sample.
 * Stop this task on silence. Never relax or re-arm the real wheel controller. */
#include "nrf_shadow_watch.h"

#include <math.h>
#include <stddef.h>
#include <stdatomic.h>

#define WATCH_MAGIC UINT32_C(0x314f4642) /* BFO1 */
#define WATCH_SEED UINT32_C(2166136261)
_Static_assert(sizeof(WatchTick) == 20 && offsetof(WatchReport, tick) == 64 &&
               sizeof(WatchReport) == 64 + 20 * WATCH_SLOTS, "BFO1 layout");
_Static_assert(SHADOW_PERIOD == 5 && WATCH_STOP_AGE > (int)HEAD_LINK_TIMEOUT_MS, "Check tail timing");

volatile WatchReport shadow_watch;
static DriveControl observation;
static bool active, stopped, gap_pending, gate_ram, heartbeat_ram;
static uint32_t next_ms, rolling;
static float speed_ram, yaw_ram;

static uint32_t fold(uint32_t state, const volatile void *buffer, size_t size)
{
    const volatile uint8_t *bytes = buffer;
    for (size_t i = 0; i < size; ++i) {
        state = (state ^ bytes[i]) * UINT32_C(16777619);
    }
    return state;
}

static void save_gate(void *context, bool on) { (void)context; gate_ram = on; }
static void save_heartbeat(void *context, bool on) { (void)context; heartbeat_ram = on; }
static bool save_motion(void *context, float speed, float yaw)
{
    (void)context;
    if (!isfinite(speed) || !isfinite(yaw) || speed < 0.0f ||
        speed > RT1186_BENCH_MAX_SPEED_MPS || fabsf(yaw) > BODY_MAX_YAW_RAD_S) return false;
    speed_ram = speed;
    yaw_ram = yaw;
    return true;
}

static void zero_ram(void)
{
    gate_ram = heartbeat_ram = false;
    speed_ram = yaw_ram = 0.0f;
}

void watch_begin(uint32_t now)
{
    active = stopped = gap_pending = false;
    zero_ram();
    rolling = WATCH_SEED;
    volatile uint8_t *storage = (volatile uint8_t *)&shadow_watch;
    for (size_t i = 0; i < sizeof shadow_watch; ++i) storage[i] = 0u;
    shadow_watch.magic = WATCH_MAGIC;
    shadow_watch.version = WATCH_VERSION;
    shadow_watch.session = SHADOW_SESSION;
    shadow_watch.physical = NRF_SHADOW_SENSORS;
    shadow_watch.start_ms = now;
    shadow_watch.wire_check = WATCH_SEED;
}

void watch_close(uint32_t reason, uint32_t now)
{
    zero_ram();
    active = false;
    shadow_watch.end_ms = now;
    shadow_watch.reason = reason;
    atomic_thread_fence(memory_order_release);
    shadow_watch.tick_check = rolling;
}

void watch_gap(void)
{
    ++shadow_watch.gaps;
    if (active) {
        body_mission_head_link_error(&observation.mission);
        gap_pending = true;
        gate_ram = false;
        speed_ram = yaw_ram = 0.0f;
    }
}

bool watch_packet(const uint8_t *frame, uint32_t arrival)
{
    /* Only accepted packets are submitted by the radio monitor. The first
     * packet fixes the origin, just as it does in the 210 ms navigation run. */
    if (!frame || stopped || shadow_watch.packets >= SHADOW_BURST) return false;
    if (active && !body_mission_receive(&observation.mission, frame, HEAD_FRAME_SIZE, arrival))
        return false;
    if (!shadow_watch.packets) shadow_watch.first_ms = arrival;
    shadow_watch.latest_ms = arrival;
    shadow_watch.wire_check = fold(shadow_watch.wire_check, frame, HEAD_FRAME_SIZE);
    ++shadow_watch.packets;
    return true;
}

bool watch_start(uint32_t now)
{
    const DriveOutputs outputs = {
        .set_gate_request = save_gate, .set_motion = save_motion, .set_heartbeat = save_heartbeat
    };
    if (active || stopped || shadow_watch.packets != 1u) return false;
    drive_control_init(&observation, &outputs, SHADOW_SESSION, now);
    if (!body_mission_set_head_transport(&observation.mission, SHADOW_AGE_BUDGET)) return false;
    shadow_watch.origin_ms = now;
    next_ms = now + SHADOW_PERIOD;
    active = true;
    return true;
}

bool watch_stopped(void) { return stopped; }

bool watch_step(uint32_t now)
{
    if (!active || stopped) return true;
    const uint32_t elapsed = now - shadow_watch.origin_ms;
    if (elapsed < next_ms - shadow_watch.origin_ms) return true;
    const uint32_t n = shadow_watch.ticks;
    if (now != next_ms || n >= WATCH_SLOTS) return false;
    const BodyMission *m = &observation.mission;
    const bool fresh = body_mission_head_current(m, now);
    const bool stop = now - shadow_watch.latest_ms >= WATCH_STOP_AGE;
    const BodyInputs input = {
        .start_permitted = !stop && elapsed >= SHADOW_SETTLE,
        .stop_requested = stop, .reference_valid = fresh, .drivetrain_healthy = true,
        .speed_ceiling_mps = RT1186_BENCH_MAX_SPEED_MPS
    };
    const BodyCommand cmd = drive_control_tick(&observation, &input, now);
    if (cmd.mode == BODY_FAULT || (cmd.mode == BODY_STOPPED) != stop ||
        gate_ram != cmd.drive_enabled || speed_ram != cmd.speed_mps || yaw_ram != cmd.yaw_rate_rad_s ||
        (gate_ram && (!fresh || !input.start_permitted || m->lock_frames < HEAD_LOCK_FRAMES ||
                      !m->received.detected || m->received.quality < HEAD_MIN_QUALITY)) ||
        (!gate_ram && (speed_ram != 0.0f || yaw_ram != 0.0f))) return false;
    if (stop) zero_ram();
    const uint8_t flags = (uint8_t)((input.start_permitted ? SHADOW_PERMIT : 0) |
        (stop ? SHADOW_STOP : 0) | (fresh ? SHADOW_FRESH : 0) |
        (m->received.detected ? SHADOW_DETECTED : 0) | (gate_ram ? SHADOW_GATE_RAM : 0) |
        (gap_pending ? SHADOW_LINK_GAP : 0) | (heartbeat_ram ? WATCH_HEART_RAM : 0));
    const WatchTick sample = {
        now, speed_ram, yaw_ram, m->received.sequence,
        m->has_sequence ? (uint16_t)(now - m->received_ms) : UINT16_MAX,
        (uint8_t)cmd.mode, flags, m->lock_frames, 0u
    };
    shadow_watch.tick[n] = sample;
    rolling = fold(rolling, &sample, sizeof sample);
    gap_pending = false;
    next_ms += SHADOW_PERIOD;
    if (stop) {
        stopped = true;
        shadow_watch.stop_ms = now;
    }
    atomic_thread_fence(memory_order_release);
    shadow_watch.ticks = n + 1u;
    return true;
}
