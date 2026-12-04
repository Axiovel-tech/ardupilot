/*
 * Reader for the RTLS tag's telemetry frames: the data of a MAVLink
 * LOGGING_DATA message, laid out as AxioStack contracts/rtls-tag-fc-log.md
 * describes (a marker byte, then type-length-payload packets).
 *
 * taglog_frame_open() checks the frame, taglog_frame_next() yields each packet
 * of a known type, and the reader counts what it refused (bad) and the
 * packets of a type it does not know (unknown). It never reads outside the
 * span it was given.
 *
 * Plain C with no ArduPilot dependency, so the unit test drives it directly.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TAGLOG_MARKER 0xA7u
#define TAGLOG_DATA_MAX 249u
#define TAGLOG_TYPE_FIRST 1u
#define TAGLOG_TYPE_LAST 14u

struct taglog_packet {
    uint8_t type;
    // the record's payload bytes; bytes the sender appended after them are not included
    const uint8_t *payload;
    uint8_t length;
    // the record starts with the flight controller's TimeUS
    bool time_us;
};

struct taglog_frame {
    const uint8_t *data;
    uint16_t length;
    uint16_t at;
    uint8_t bad;
    uint8_t unknown;
};

// false when the frame is refused whole, counted in frame->bad
bool taglog_frame_open(struct taglog_frame *frame, const uint8_t *data, uint16_t length);

// false when no packet of a known type is left
bool taglog_frame_next(struct taglog_frame *frame, struct taglog_packet *packet);

#ifdef __cplusplus
}
#endif
