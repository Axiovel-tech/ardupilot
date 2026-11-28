#include "AP_TagLog.h"

#if AP_TAGLOG_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>

#include "LogStructure.h"

static_assert(LOG_TGAN_MSG - LOG_TGEP_MSG == TAGLOG_TYPE_LAST - TAGLOG_TYPE_FIRST,
              "TG* log ids must follow the packet types");
static_assert(LOG_XKAV_MSG < LOG_TGEP_MSG, "TG* log ids collide with the ids before them");

void AP_TagLog::handle_logging_data(const mavlink_message_t &msg)
{
    if (mavlink_msg_logging_data_get_target_system(&msg) != mavlink_system.sysid ||
        mavlink_msg_logging_data_get_target_component(&msg) != mavlink_system.compid) {
        return;
    }
    mavlink_logging_data_t frame;
    mavlink_msg_logging_data_decode(&msg, &frame);

    const uint64_t now_us = AP_HAL::micros64();
    struct taglog_frame reader;
    if (taglog_frame_open(&reader, frame.data, frame.length)) {
        frames++;
        last_sequence = frame.sequence;
        struct taglog_packet packet;
        while (taglog_frame_next(&reader, &packet)) {
            write_packet(packet, now_us);
        }
    }
    bad += reader.bad;
    unknown += reader.unknown;

    if (now_us - last_counters_us >= 1000000U) {
        write_counters(now_us);
    }
}

// WriteBlock, not WriteCriticalBlock: when the log buffer runs short these are
// dropped, as the vehicle's own non-critical records are, and the critical
// ones keep their reserve
void AP_TagLog::write_packet(const struct taglog_packet &packet, uint64_t time_us) const
{
    uint8_t record[LOG_PACKET_HEADER_LEN + sizeof(time_us) + TAGLOG_DATA_MAX];
    record[0] = HEAD_BYTE1;
    record[1] = HEAD_BYTE2;
    record[2] = LOG_TGEP_MSG + (packet.type - TAGLOG_TYPE_FIRST);
    uint16_t length = LOG_PACKET_HEADER_LEN;
    if (packet.time_us) {
        memcpy(&record[length], &time_us, sizeof(time_us));
        length += sizeof(time_us);
    }
    memcpy(&record[length], packet.payload, packet.length);
    length += packet.length;
    AP::logger().WriteBlock(record, length);
}

void AP_TagLog::write_counters(uint64_t time_us)
{
    const struct log_TGFC pkt {
        LOG_PACKET_HEADER_INIT(LOG_TGFC_MSG),
        time_us  : time_us,
        frames   : frames,
        sequence : last_sequence,
        bad      : bad,
        unknown  : unknown,
    };
    AP::logger().WriteBlock(&pkt, sizeof(pkt));
    last_counters_us = time_us;
}

static AP_TagLog taglog_singleton;

namespace AP {

AP_TagLog &taglog()
{
    return taglog_singleton;
}

};

#endif  // AP_TAGLOG_ENABLED
