#ifndef SMARTCAR_HEAD_LINK_H
#define SMARTCAR_HEAD_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
    HEAD_FRAME_SIZE = 16,
    /* Let any pre-reset observation expire before a restarted sender uses
     * sequence 1 again. Keep this above the body's full observation budget. */
    HEAD_BOOT_QUIET_MS = 120u,
};

typedef struct {
    uint32_t session;
    uint16_t sequence;
    uint16_t sample_age_ms;
    int16_t bearing_cdeg;
    uint16_t range_mm;
    uint8_t quality;
    bool detected;
} HeadFrame;

typedef struct {
    uint8_t bytes[HEAD_FRAME_SIZE];
    uint8_t used;
    uint32_t bad_candidates;
} HeadByteStream;

uint16_t head_frame_crc16(const uint8_t *bytes, size_t length);
bool head_frame_encode(const HeadFrame *frame, uint8_t bytes[HEAD_FRAME_SIZE]);
bool head_frame_decode(const uint8_t *bytes, size_t length, HeadFrame *frame);

/* Feed bytes in order. A non-null result points to one validated frame until
 * the next call. Zero-initialize at startup, and clear used after a UART error. */
const uint8_t *head_stream_push(HeadByteStream *stream, uint8_t byte);

#endif
