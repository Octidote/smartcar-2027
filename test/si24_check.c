#include "si24_observation.h"
#include "observation_link.h"
#include "params.h"

#ifdef NDEBUG
#error "The bench assertions must run"
#endif
#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct Chip {
    uint8_t registers[32][5], tx[16], rx[3][16];
    unsigned queued;
    bool ce, loaded, no_tx, bus_failure, corrupt_readback;
    uint32_t now, delay, stall;
    struct Chip *peer;
} Chip;

static bool spi(void *context, const uint8_t *tx, uint8_t *rx, size_t count)
{
    Chip *chip = context;
    if (chip->bus_failure) return false;
    chip->now += chip->stall;
    chip->stall = 0;
    rx[0] = chip->registers[7][0];
    const uint8_t cmd = tx[0];
    if (cmd == 0xe1u) {
        chip->loaded = false;
    } else if (cmd == 0xe2u) {
        chip->queued = 0;
    } else if (cmd == 0xb0u || cmd == 0xa0u) {
#ifdef RADIO_NRF24L01
        assert(cmd == 0xa0u && chip->registers[0x1d][0] == 0);
        assert(chip->registers[1][0] == 0 && chip->registers[4][0] == 0);
#else
        assert(cmd == 0xb0u && chip->registers[0x1d][0] == 1);
#endif
        assert(count == 17 && !chip->loaded && !chip->ce);
        memcpy(chip->tx, tx + 1, 16);
        chip->loaded = true;
    } else if (cmd == 0x61u) {
        assert(count == 17 && chip->queued);
        memcpy(rx + 1, chip->rx[0], 16);
        --chip->queued;
        memmove(chip->rx[0], chip->rx[1], chip->queued * 16u);
    } else if (cmd == 0x17u) {
        rx[1] = (uint8_t)((chip->queued ? 0u : 1u) | (chip->loaded ? 0u : 16u));
    } else if (cmd == 0x27u) {
        chip->registers[7][0] &= (uint8_t)~tx[1];
    } else {
        assert(cmd < 64 && count <= 6);
#ifdef RADIO_NRF24L01
        /* nRF24L01 V2.0 powers up with these features inaccessible. */
        if ((cmd & 31u) >= 0x1cu) {
            assert(count == 2 && !tx[1]);
            rx[1] = 0;
            return true;
        }
#endif
        if (cmd & 32u) memcpy(chip->registers[cmd & 31u], tx + 1, count - 1u);
        else memcpy(rx + 1, chip->registers[cmd], count - 1u);
        if (chip->corrupt_readback && cmd == 5u) rx[1] ^= 1u;
    }
    return true;
}

static void set_ce(void *context, bool high)
{
    Chip *chip = context;
    if (high) chip->delay = 0;
    if (!high && chip->ce && chip->loaded && !chip->no_tx) {
        assert(chip->delay >= 10 && chip->registers[0][0] == 14);
        Chip *peer = chip->peer;
        if (peer && peer->ce && peer->queued < 3 && peer->registers[0][0] == 15 &&
            peer->registers[5][0] == chip->registers[5][0] &&
            !memcmp(chip->registers[16], peer->registers[10], 5)) {
            memcpy(peer->rx[peer->queued++], chip->tx, 16);
            peer->registers[7][0] |= 64u;
        }
        chip->registers[7][0] |= 32u;
        chip->loaded = false;
    }
    chip->ce = high;
}

static void pause_us(void *context, uint32_t us) { ((Chip *)context)->delay += us; }
static uint32_t now_ms(void *context) { return ((Chip *)context)->now; }
static Si24Bus bus(Chip *chip) { return (Si24Bus){chip, spi, set_ce, pause_us, now_ms}; }

static void send_window(Si24Link *tx, uint16_t sequence, uint16_t age)
{
    uint8_t frame[HEAD_FRAME_SIZE];
    const BeaconObservation observation = {.detected = true, .bearing_rad = 0.2f, .directionality = 0.9f};
    assert(observation_encode(&observation, 123u, sequence, age, frame));
    assert(si24_send(tx, frame));
}

void check_si24_link(void)
{
    const uint8_t address[5] = {0xb3, 0xe2, 0x36, 0x6c, 0x91};
    Chip body = {.now = UINT32_MAX - 6u}, head = {.peer = &body};
    Si24Link tx, rx;
    BodyMission mission;
    body_mission_init(&mission, 123u, body.now - 5u);
    assert(!si24_init(&tx, bus(&head), SI24_HEAD, 81, address));
    head.corrupt_readback = true;
    assert(!si24_init(&tx, bus(&head), SI24_HEAD, 42, address) && !head.ce);
    head.corrupt_readback = false;
    assert(si24_init(&tx, bus(&head), SI24_HEAD, 42, address));
    assert(si24_init(&rx, bus(&body), SI24_BODY, 42, address));
    assert(body.ce && !head.ce && body.registers[17][0] == HEAD_FRAME_SIZE);
    assert(!body.registers[1][0] && !head.registers[1][0] && !head.registers[4][0]);
#ifdef RADIO_NRF24L01
    assert(head.registers[6][0] == 1 && body.registers[6][0] == 1);
#else
    assert(head.registers[6][0] == 8 && body.registers[6][0] == 8);
#endif
    assert(si24_observation_step(&rx, &mission) == SI24_FAULT);
    assert(body_mission_set_head_transport(&mission, 6));
    BodyInputs inputs = {.drivetrain_healthy = true, .reference_valid = true, .speed_ceiling_mps = 0.3f};
    assert(!body_mission_tick(&mission, &inputs, body.now - 5u).drive_enabled);
    inputs.start_permitted = true;
    assert(body_mission_tick(&mission, &inputs, body.now).mode == BODY_WAIT_BEACON);
    for (unsigned i = 0; i < 4; ++i) {
        for (unsigned j = 0; j < 3; ++j) {
            ++body.now;
            assert(si24_observation_step(&rx, &mission) == SI24_IDLE);
        }
        ++body.now;
        send_window(&tx, (uint16_t)(65534u + i), 1);
        assert(si24_observation_step(&rx, &mission) == SI24_FRAME);
    }
    assert(mission.lock_frames == HEAD_LOCK_FRAMES && mission.received.sequence == 1u);
    assert(mission.received.quality == 90u && mission.received.bearing_cdeg == 1146);
    assert(body_mission_head_current(&mission, body.now));
    assert(!body_mission_head_current(&mission, body.now + HEAD_LINK_TIMEOUT_MS));
    const BodyCommand tracking = body_mission_tick(&mission, &inputs, body.now);
    assert(tracking.drive_enabled && tracking.speed_mps > 0.0f);
    send_window(&tx, 2, 0);
    body.now += 3u;
    assert(si24_observation_step(&rx, &mission) == SI24_GAP && body.queued == 0);
    assert(mission.lock_frames == 0 && !mission.recent_frame);
    body.now += 2u;
    const BodyCommand stopped = body_mission_tick(&mission, &inputs, body.now);
    assert(!stopped.drive_enabled && stopped.speed_mps == 0.0f && stopped.yaw_rate_rad_s == 0.0f);
    send_window(&tx, 3, 0);
    send_window(&tx, 4, 0);
    assert(si24_observation_step(&rx, &mission) == SI24_GAP && body.queued == 0);
    send_window(&tx, 5, 0);
    body.rx[0][11] ^= 4u;
    assert(si24_observation_step(&rx, &mission) == SI24_GAP);
    send_window(&tx, 6, 94);
    assert(si24_observation_step(&rx, &mission) == SI24_GAP && !mission.recent_frame);
    send_window(&tx, 7, 0);
    body.stall = 3u;
    assert(si24_observation_step(&rx, &mission) == SI24_GAP && !body.queued);
    assert(si24_observation_step(&rx, &mission) == SI24_GAP);
    send_window(&tx, 8, 0);
    assert(si24_observation_step(&rx, &mission) == SI24_FRAME && mission.lock_frames == 1);
    send_window(&tx, 8, 0);
    assert(si24_observation_step(&rx, &mission) == SI24_GAP && !mission.recent_frame);
    for (unsigned i = 0; i < 3; ++i) {
        body.now += 2u;
        assert(si24_observation_step(&rx, &mission) == SI24_IDLE);
        body.now += 2u;
        send_window(&tx, (uint16_t)(9u + i), 0);
        assert(si24_observation_step(&rx, &mission) == SI24_FRAME);
        assert(body_mission_tick(&mission, &inputs, body.now).drive_enabled == (i == 2u));
    }
    body.bus_failure = true;
    assert(si24_observation_step(&rx, &mission) == SI24_FAULT && !body.ce && !rx.ready);
    assert(!body_mission_tick(&mission, &inputs, body.now + 5u).drive_enabled);
    body.bus_failure = false;
    assert(si24_init(&rx, bus(&body), SI24_BODY, 43, address));
    send_window(&tx, 9, 0);
    assert(si24_observation_step(&rx, &mission) == SI24_IDLE);
    head.no_tx = true;
    head.now = UINT32_MAX;
    assert(si24_begin_send(&tx, head.tx));
    assert(!si24_begin_send(&tx, head.tx));
    assert(si24_finish_send(&tx) == SI24_IDLE);
    head.now = 0;
    head.loaded = false;
    head.registers[7][0] |= 32u;
    assert(si24_finish_send(&tx) == SI24_FRAME && !tx.transmitting);
    assert(si24_begin_send(&tx, head.tx));
    head.now += 3u;
    assert(si24_finish_send(&tx) == SI24_FAULT && !tx.ready && !head.ce);
    assert(si24_init(&tx, bus(&head), SI24_HEAD, 42, address));
    assert(!si24_send(&tx, head.tx) && !tx.ready && !head.ce);
#ifdef RADIO_NRF24L01
    puts("nRF24L01 mock: fixed payload, wrap, timeout, backlog, CRC, age, stall, duplicate and bus faults passed");
#else
    puts("Si24R1 mock: observation, wrap, timeout, backlog, CRC, age, stall, duplicate and bus faults passed");
#endif
}
#ifdef RADIO_NRF24L01
int main(void)
{
    check_si24_link();
    return 0;
}
#endif
