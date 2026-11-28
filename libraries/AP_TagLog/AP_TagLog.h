/*
 * Writes the RTLS tag's telemetry packets, which arrive in MAVLink
 * LOGGING_DATA frames addressed to this vehicle, into the DataFlash log as
 * the records of AxioStack contracts/rtls-tag-fc-log.md.
 */

#pragma once

#include "AP_TagLog_config.h"

#if AP_TAGLOG_ENABLED

#include <GCS_MAVLink/GCS_MAVLink.h>

#include "TagLog_Frame.h"

class AP_TagLog {
public:
    void handle_logging_data(const mavlink_message_t &msg);

private:
    void write_packet(const struct taglog_packet &packet, uint64_t time_us) const;
    void write_counters(uint64_t time_us);

    uint32_t frames;
    uint16_t last_sequence;
    uint32_t bad;
    uint32_t unknown;
    uint64_t last_counters_us;
};

namespace AP {
    AP_TagLog &taglog();
};

#endif  // AP_TAGLOG_ENABLED
