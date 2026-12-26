#include "si24_link.h"

#include <string.h>

/* Si24R1 V1.2 sections 3, 5, 6 or Nordic nRF24L01 rev 2.0 sections
 * 7.10, 8 and 9. Fixed width, single pipe, no auto ACK or retransmit.
 * Separate builds avoid sending ACTIVATE or probing a live transmitter. */
#ifdef RADIO_NRF24L01
/* 1 Mbps, -18 dBm, normal LNA gain. W_TX_PAYLOAD requires no ACTIVATE. */
enum { SETUP_VALUE = 0x01, WRITE_FRAME = 0xa0, HEAD_FEATURE = 0 };
#else
enum { SETUP_VALUE = 0x08, WRITE_FRAME = 0xb0, HEAD_FEATURE = 1 };
#endif
enum {
    CONFIG = 0x00, EN_AA = 0x01, EN_RXADDR = 0x02, SETUP_AW = 0x03, SETUP_RETR = 0x04,
    RF_CH = 0x05, RF_SETUP = 0x06, STATUS = 0x07, RX_ADDR_P0 = 0x0a, TX_ADDR = 0x10,
    RX_PW_P0 = 0x11, FIFO_STATUS = 0x17, DYNPD = 0x1c, FEATURE = 0x1d,
    WRITE = 0x20, READ_PAYLOAD = 0x61, FLUSH_TX = 0xe1, FLUSH_RX = 0xe2,
    CLEAR_ALL = 0x70, TX_DS = 0x20, MAX_RT = 0x10, RX_EMPTY = 1, TX_EMPTY = 0x10,
    TX_CONFIG = 0x0e, RX_CONFIG = 0x0f
};
_Static_assert(HEAD_FRAME_SIZE == 16, "Check RF timing and width if the packet format changes");

static Si24Result fault(Si24Link *link)
{
    link->bus.ce(link->bus.context, false);
    link->ready = false;
    link->transmitting = false;
    return SI24_FAULT;
}

static bool transfer(Si24Link *link, uint8_t command, const uint8_t *data, uint8_t *out, size_t len)
{
    uint8_t tx[1 + HEAD_FRAME_SIZE] = {command}, rx[1 + HEAD_FRAME_SIZE] = {0};
    if (data) memcpy(tx + 1, data, len);
    if (!link->bus.spi(link->bus.context, tx, rx, len + 1u) || (rx[0] & 0x80u)) return false;
    if (out) memcpy(out, rx + 1, len);
    return true;
}

static bool reg_write(Si24Link *link, uint8_t reg, uint8_t value)
{
    return transfer(link, (uint8_t)(WRITE | reg), &value, NULL, 1);
}

static bool reg_read(Si24Link *link, uint8_t reg, uint8_t *value)
{
    return transfer(link, reg, NULL, value, 1);
}

static bool configure(Si24Link *link, uint8_t reg, uint8_t value)
{
    uint8_t readback;
    return reg_write(link, reg, value) && reg_read(link, reg, &readback) && value == readback;
}

static bool clear_fifo(Si24Link *link, uint8_t command)
{
    return transfer(link, command, NULL, NULL, 0) && reg_write(link, STATUS, CLEAR_ALL);
}

bool si24_init(Si24Link *link, Si24Bus bus, Si24Role role, uint8_t channel,
               const uint8_t address[SI24_ADDRESS_SIZE])
{
    if (!link) return false;
    *link = (Si24Link){.bus = bus, .role = role};
    if (!bus.ce || !bus.spi || !bus.wait_us || !bus.millis) return false;
    bus.ce(bus.context, false);
    if (!address || (role != SI24_HEAD && role != SI24_BODY) || channel < 2 || channel > 80) return false;
    const uint8_t registers[][2] = {
        {CONFIG, 0x0c}, {EN_AA, 0}, {EN_RXADDR, 1}, {SETUP_AW, 3}, {SETUP_RETR, 0},
        {RF_CH, channel}, {RF_SETUP, SETUP_VALUE}, {RX_PW_P0, HEAD_FRAME_SIZE}, {DYNPD, 0},
        {FEATURE, role == SI24_HEAD ? HEAD_FEATURE : 0u}
    };
    for (size_t i = 0; i < sizeof registers / sizeof registers[0]; ++i) {
        if (!configure(link, registers[i][0], registers[i][1])) return false;
    }
    const uint8_t reg = role == SI24_HEAD ? TX_ADDR : RX_ADDR_P0;
    uint8_t check[SI24_ADDRESS_SIZE];
    if (!transfer(link, (uint8_t)(WRITE | reg), address, NULL, sizeof check) ||
        !transfer(link, reg, NULL, check, sizeof check) || memcmp(address, check, sizeof check) ||
        !clear_fifo(link, FLUSH_TX) || !clear_fifo(link, FLUSH_RX) ||
        !configure(link, CONFIG, role == SI24_HEAD ? TX_CONFIG : RX_CONFIG)) return false;
    bus.wait_us(bus.context, 3000u);
    if (role == SI24_BODY) {
        bus.ce(bus.context, true);
        bus.wait_us(bus.context, 150u);
    }
    link->last_poll_ms = bus.millis(bus.context);
    link->ready = true;
    return true;
}

bool si24_begin_send(Si24Link *link, const uint8_t frame[HEAD_FRAME_SIZE])
{
    HeadFrame decoded;
    if (!link || !link->ready || link->transmitting || link->role != SI24_HEAD || !frame ||
        !head_frame_decode(frame, HEAD_FRAME_SIZE, &decoded)) return false;
    Si24Bus bus = link->bus;
    const uint32_t started = bus.millis(bus.context);
    uint8_t value;
    if (reg_read(link, CONFIG, &value) && value == TX_CONFIG &&
        clear_fifo(link, FLUSH_TX) && transfer(link, WRITE_FRAME, frame, NULL, HEAD_FRAME_SIZE) &&
        bus.millis(bus.context) - started <= 1u) {
        bus.ce(bus.context, true);
        bus.wait_us(bus.context, 15u);
        bus.ce(bus.context, false);
        link->tx_started_ms = started;
        link->transmitting = true;
        return true;
    }
    fault(link);
    return false;
}

Si24Result si24_finish_send(Si24Link *link)
{
    if (!link || !link->ready || !link->transmitting) return SI24_FAULT;
    uint8_t value;
    if (!reg_read(link, STATUS, &value) || (value & MAX_RT) ||
        link->bus.millis(link->bus.context) - link->tx_started_ms > 2u) return fault(link);
    if (!(value & TX_DS)) return SI24_IDLE;
    if (!reg_read(link, FIFO_STATUS, &value) || value != (RX_EMPTY | TX_EMPTY) ||
        !reg_write(link, STATUS, TX_DS)) return fault(link);
    link->transmitting = false;
    return SI24_FRAME;
}

bool si24_send(Si24Link *link, const uint8_t frame[HEAD_FRAME_SIZE])
{
    if (!si24_begin_send(link, frame)) return false;
    for (unsigned i = 0; i < 32u; ++i) {
        link->bus.wait_us(link->bus.context, 15u);
        const Si24Result result = si24_finish_send(link);
        if (result != SI24_IDLE) return result == SI24_FRAME;
    }
    fault(link);
    return false;
}

static Si24Result drop(Si24Link *link)
{
    ++link->discarded;
    if (!clear_fifo(link, FLUSH_RX)) return fault(link);
    return SI24_GAP;
}

Si24Result si24_poll(Si24Link *link, uint8_t frame[HEAD_FRAME_SIZE], uint32_t *arrival_ms)
{
    if (!link || !link->ready || link->role != SI24_BODY || !frame || !arrival_ms) return SI24_FAULT;
    const Si24Bus bus = link->bus;
    const uint32_t now = bus.millis(bus.context);
    const uint32_t gap = now - link->last_poll_ms;
    link->last_poll_ms = now;
    if (gap > SI24_MAX_POLL_MS) return drop(link);
    uint8_t value;
    if (!reg_read(link, CONFIG, &value) || value != RX_CONFIG ||
        !reg_read(link, FIFO_STATUS, &value)) return fault(link);
    if (bus.millis(bus.context) - now > 1u) return drop(link);
    if (!(value & TX_EMPTY) || (value & 0xeCu) || (value & 3u) == 3u) return fault(link);
    if (value & RX_EMPTY) return SI24_IDLE;
    uint8_t candidate[HEAD_FRAME_SIZE];
    if (!transfer(link, READ_PAYLOAD, NULL, candidate, sizeof candidate) ||
        !reg_write(link, STATUS, CLEAR_ALL) || !reg_read(link, FIFO_STATUS, &value)) return fault(link);
    HeadFrame decoded;
    if (value != (TX_EMPTY | RX_EMPTY) || bus.millis(bus.context) - now > 1u ||
        !head_frame_decode(candidate, sizeof candidate, &decoded)) return drop(link);
    memcpy(frame, candidate, sizeof candidate);
    *arrival_ms = now;
    return SI24_FRAME;
}
