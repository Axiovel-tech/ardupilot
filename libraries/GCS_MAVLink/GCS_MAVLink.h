/// @file	GCS_MAVLink.h
/// @brief	One size fits all header for MAVLink integration.
#pragma once

#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Networking/AP_Networking_Config.h>

// we have separate helpers disabled to make it possible
// to select MAVLink 1.0 in the arduino GUI build
#define MAVLINK_SEPARATE_HELPERS
#define MAVLINK_NO_CONVERSION_HELPERS

#define MAVLINK_SEND_UART_BYTES(chan, buf, len) comm_send_buffer(chan, buf, len)

#define MAVLINK_START_UART_SEND(chan, size) comm_send_lock(chan, size)
#define MAVLINK_END_UART_SEND(chan, size) comm_send_unlock(chan)

#ifndef MAVLINK_COMM_NUM_BUFFERS
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
#define MAVLINK_COMM_NUM_BUFFERS 16
#elif HAL_PROGRAM_SIZE_LIMIT_KB > 1024
// allow 8 telemetry ports, allowing for extra networking or CAN ports
#define MAVLINK_COMM_NUM_BUFFERS 8
#else
// allow five telemetry ports
#define MAVLINK_COMM_NUM_BUFFERS 5
#endif
#endif  // MAVLINK_COMM_NUM_BUFFERS

typedef uint32_t mavlink_channel_mask_t;

#define MAVLINK_GET_CHANNEL_BUFFER 1
#define MAVLINK_GET_CHANNEL_STATUS 1

/*
  The MAVLink protocol code generator does its own alignment, so
  alignment cast warnings can be ignored
 */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wcast-align"

#if defined(__GNUC__) && __GNUC__ >= 9
#pragma GCC diagnostic ignored "-Waddress-of-packed-member"
#endif

#include "include/mavlink/v2.0/all/version.h"

#define MAVLINK_MAX_PAYLOAD_LEN 255

#include "include/mavlink/v2.0/mavlink_types.h"

/// MAVLink streams used for each telemetry port
extern AP_HAL::UARTDriver	*mavlink_comm_port[MAVLINK_COMM_NUM_BUFFERS];
extern bool gcs_alternative_active[MAVLINK_COMM_NUM_BUFFERS];

/// MAVLink system definition
extern mavlink_system_t mavlink_system;

/// Sanity check MAVLink channel
///
/// @param chan		Channel to send to
static inline bool valid_channel(mavlink_channel_t chan)
{
    return static_cast<int>(chan) < MAVLINK_COMM_NUM_BUFFERS;
}

mavlink_message_t* mavlink_get_channel_buffer(uint8_t chan);
mavlink_status_t* mavlink_get_channel_status(uint8_t chan);

void comm_send_buffer(mavlink_channel_t chan, const uint8_t *buf, uint8_t len);

/// Check for available transmit space on the nominated MAVLink channel
///
/// @param chan		Channel to check
/// @returns		Number of bytes available
uint16_t comm_get_txspace(mavlink_channel_t chan);

#define MAVLINK_USE_CONVENIENCE_FUNCTIONS

#pragma GCC diagnostic push
// mavlink relies on strncpy() supporting deliberate truncation
#if !defined(__clang__)  // avoid -Wunknown-warning-option
#pragma GCC diagnostic ignored "-Wstringop-truncation"
#endif  // clang
#include "include/mavlink/v2.0/all/mavlink.h"
#pragma GCC diagnostic pop

/*
  the number of bytes the parser will consume before the frame it is
  parsing ends: the rest of the payload, the checksum and any
  signature. Outside a payload, where the frame's length is not yet
  known or there is no frame, this is one byte.
 */
static inline uint16_t mavlink_frame_bytes_left(const mavlink_message_t &rxmsg, const mavlink_status_t &status)
{
    const uint16_t signature = (rxmsg.incompat_flags & MAVLINK_IFLAG_SIGNED) ? MAVLINK_SIGNATURE_BLOCK_LEN : 0;
    switch (status.parse_state) {
    case MAVLINK_PARSE_STATE_GOT_MSGID3:
        return rxmsg.len - status.packet_idx + MAVLINK_NUM_CHECKSUM_BYTES + signature;
    case MAVLINK_PARSE_STATE_GOT_PAYLOAD:
        return MAVLINK_NUM_CHECKSUM_BYTES + signature;
    case MAVLINK_PARSE_STATE_GOT_CRC1:
    case MAVLINK_PARSE_STATE_GOT_BAD_CRC1:
        return 1 + signature;
    case MAVLINK_PARSE_STATE_SIGNATURE_WAIT:
    case MAVLINK_PARSE_STATE_SIGNATURE_WAIT_BAD_CRC:
        return status.signature_wait;
    default:
        return 1;
    }
}

// lock and unlock a channel, for multi-threaded mavlink send
void comm_send_lock(mavlink_channel_t chan, uint16_t size);
void comm_send_unlock(mavlink_channel_t chan);
HAL_Semaphore &comm_chan_lock(mavlink_channel_t chan);

#pragma GCC diagnostic pop
