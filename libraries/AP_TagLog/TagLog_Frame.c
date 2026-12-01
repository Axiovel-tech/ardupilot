#include "TagLog_Frame.h"

#include <stddef.h>

struct layout {
    uint8_t length;
    bool time_us;
};

// payload lengths of AxioStack contracts/rtls-tag-fc-log.md, indexed by packet type
static const struct layout layouts[TAGLOG_TYPE_LAST + 1] = {
    [1] = { 30, true },   // TGEP
    [2] = { 12, true },   // TGNT
    [3] = { 10, true },   // TGRS
    [4] = { 42, false },  // TGAM
    [5] = { 21, true },   // TGLN
    [6] = { 40, true },   // TGTK
    [7] = { 22, true },   // TGTH
    [8] = { 49, true },   // TGRD
    [9] = { 33, true },   // TGLK
    [10] = { 55, true },  // TGST
    [11] = { 29, true },  // TGEV
    [12] = { 69, true },  // TGMS
    [13] = { 18, true },  // TGFD
    [14] = { 17, true },  // TGAN
};

bool taglog_frame_open(struct taglog_frame *frame, const uint8_t *data, uint16_t length)
{
    frame->data = data;
    frame->length = length;
    frame->at = 1;
    frame->bad = 0;
    frame->unknown = 0;
    if (length == 0 || length > TAGLOG_DATA_MAX || data[0] != TAGLOG_MARKER) {
        frame->bad = 1;
        frame->at = length;
        return false;
    }
    return true;
}

bool taglog_frame_next(struct taglog_frame *frame, struct taglog_packet *packet)
{
    while (frame->at < frame->length) {
        const uint16_t left = frame->length - frame->at;
        if (left < 2 || frame->data[frame->at + 1] > left - 2) {
            frame->bad++;
            frame->at = frame->length;
            return false;
        }
        const uint8_t type = frame->data[frame->at];
        const uint8_t length = frame->data[frame->at + 1];
        const uint8_t *payload = &frame->data[frame->at + 2];
        frame->at += 2 + length;

        if (type < TAGLOG_TYPE_FIRST || type > TAGLOG_TYPE_LAST) {
            frame->unknown++;
            continue;
        }
        const struct layout *layout = &layouts[type];
        if (length < layout->length) {
            frame->bad++;
            continue;
        }
        packet->type = type;
        packet->payload = payload;
        packet->length = layout->length;
        packet->time_us = layout->time_us;
        return true;
    }
    return false;
}
