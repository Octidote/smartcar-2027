#include "head_link.h"

#include <string.h>

static bool frame_marker(uint8_t byte)
{
    return (byte & 0xfeu) == 0x10u;
}

static uint16_t read_u16(const uint8_t *bytes)
{
    return (uint16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
}

static void write_u16(uint8_t *bytes, uint16_t value)
{
    bytes[0] = (uint8_t)value;
    bytes[1] = (uint8_t)(value >> 8);
}

uint16_t head_frame_crc16(const uint8_t *bytes, size_t length)
{
    uint16_t crc = UINT16_MAX;
    for (size_t i = 0; i < length; ++i) {
        crc ^= (uint16_t)((uint16_t)bytes[i] << 8);
        for (unsigned bit = 0; bit < 8; ++bit) {
            uint32_t next = (uint32_t)crc << 1;
            crc = (uint16_t)((crc & 0x8000u) ? next ^ 0x1021u : next);
        }
    }
    return crc;
}

static bool valid_frame(const HeadFrame *frame)
{
    if (!frame->detected) {
        return frame->quality == 0 && frame->bearing_cdeg == 0 && frame->range_mm == 0;
    }
    return frame->quality > 0 && frame->quality <= 100 &&
           frame->bearing_cdeg >= -18000 && frame->bearing_cdeg <= 18000;
}

bool head_frame_encode(const HeadFrame *frame, uint8_t bytes[HEAD_FRAME_SIZE])
{
    if (!valid_frame(frame)) {
        return false;
    }
    bytes[0] = 0x10u | (frame->detected ? 1u : 0u);
    bytes[1] = frame->quality;
    write_u16(bytes + 2, (uint16_t)frame->session);
    write_u16(bytes + 4, (uint16_t)(frame->session >> 16));
    write_u16(bytes + 6, frame->sequence);
    write_u16(bytes + 8, frame->sample_age_ms);
    write_u16(bytes + 10, (uint16_t)frame->bearing_cdeg);
    write_u16(bytes + 12, frame->range_mm);
    write_u16(bytes + 14, head_frame_crc16(bytes, 14));
    return true;
}

bool head_frame_decode(const uint8_t *bytes, size_t length, HeadFrame *frame)
{
    if (length != HEAD_FRAME_SIZE || !frame_marker(bytes[0]) ||
        head_frame_crc16(bytes, 14) != read_u16(bytes + 14)) {
        return false;
    }
    uint16_t bearing = read_u16(bytes + 10);
    int32_t signed_bearing = (int32_t)bearing;
    if (bearing > INT16_MAX) {
        signed_bearing -= 65536;
    }
    HeadFrame decoded = {
        .session = (uint32_t)read_u16(bytes + 2) | ((uint32_t)read_u16(bytes + 4) << 16),
        .sequence = read_u16(bytes + 6),
        .sample_age_ms = read_u16(bytes + 8),
        .bearing_cdeg = (int16_t)signed_bearing,
        .range_mm = read_u16(bytes + 12),
        .quality = bytes[1],
        .detected = (bytes[0] & 1u) != 0
    };
    if (!valid_frame(&decoded)) {
        return false;
    }
    *frame = decoded;
    return true;
}

const uint8_t *head_stream_push(HeadByteStream *stream, uint8_t byte)
{
    if (stream->used == 0 && !frame_marker(byte)) {
        return NULL;
    }
    stream->bytes[stream->used++] = byte;
    if (stream->used < HEAD_FRAME_SIZE) {
        return NULL;
    }

    HeadFrame decoded;
    if (head_frame_decode(stream->bytes, sizeof stream->bytes, &decoded)) {
        stream->used = 0;
        return stream->bytes;
    }

    ++stream->bad_candidates;
    unsigned start = 1;
    while (start < HEAD_FRAME_SIZE && !frame_marker(stream->bytes[start])) {
        ++start;
    }
    stream->used = (uint8_t)(HEAD_FRAME_SIZE - start);
    memmove(stream->bytes, stream->bytes + start, stream->used);
    return NULL;
}
