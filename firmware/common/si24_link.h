#ifndef SMARTCAR_SI24_LINK_H
#define SMARTCAR_SI24_LINK_H

#include "head_link.h"

/* One blocking full-duplex SPI transaction per call. The board layer must
 * bound its timeout and release CSN even on failure. Single task ownership. */
typedef struct {
    void *context;
    bool (*spi)(void *context, const uint8_t *tx, uint8_t *rx, size_t count);
    void (*ce)(void *context, bool high);
    void (*wait_us)(void *context, uint32_t us);
    uint32_t (*millis)(void *context);
} Si24Bus;

typedef enum { SI24_HEAD, SI24_BODY } Si24Role;
typedef enum { SI24_FAULT, SI24_GAP, SI24_IDLE, SI24_FRAME } Si24Result;
enum { SI24_ADDRESS_SIZE = 5, SI24_MAX_POLL_MS = 2, SI24_MIN_BENCH_BOUND_MS = 5 };

typedef struct {
    Si24Bus bus;
    Si24Role role;
    bool ready;
    bool transmitting;
    uint32_t tx_started_ms;
    uint32_t last_poll_ms;
    uint32_t discarded;
} Si24Link;

/* Call with the drive gate off, after the supply has been stable for 100 ms.
 * Address is supplied least significant byte first. Channel must be agreed
 * by both endpoints and permitted at the bench. */
bool si24_init(Si24Link *link, Si24Bus bus, Si24Role role, uint8_t channel,
               const uint8_t address[SI24_ADDRESS_SIZE]);
/* Submit only the current window. Success indicates local TX, never delivery. */
bool si24_send(Si24Link *link, const uint8_t frame[HEAD_FRAME_SIZE]);
/* Service from the capture loop. IDLE means still pending, FRAME means local TX done. */
bool si24_begin_send(Si24Link *link, const uint8_t frame[HEAD_FRAME_SIZE]);
Si24Result si24_finish_send(Si24Link *link);
/* Poll every millisecond. Only SI24_FRAME publishes bytes. On GAP or FAULT
 * invalidate the optical lock immediately. FAULT requires reinitialization. */
Si24Result si24_poll(Si24Link *link, uint8_t frame[HEAD_FRAME_SIZE], uint32_t *arrival_ms);

#endif
