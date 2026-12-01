/*
  GCS_MAVLINK::update_receive() reads the UART up to the end of the
  frame being parsed (mavlink_frame_bytes_left()) instead of one byte
  at a time. These tests feed random streams through the parser both
  ways and check the reads change nothing: the same frames complete at
  the same bytes, and every message a handler can see (framing OK)
  completes on the last byte of a read, so the bytes after it are still
  in the UART while it is handled. Bad frames reach no message handler
  (only forwarding and scripting see them, and neither reads the port);
  the parser reports a signed frame with a bad checksum twice, at its
  checksum and at its end. This checks the helper and the read sizes;
  test_mavlink_receive drives update_receive() itself.
 */
#include <AP_gtest.h>

#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS_MAVLink.h>

#include <stdlib.h>
#include <vector>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

namespace {

struct Event {
    size_t end;             // index of the byte that completed the frame
    uint8_t framing;
    uint32_t msgid;
    uint8_t seq;
    uint8_t len;
    uint16_t checksum;

    bool operator==(const Event &o) const {
        return end == o.end && framing == o.framing && msgid == o.msgid &&
            seq == o.seq && len == o.len && checksum == o.checksum;
    }
};

// message ids with a crc_extra; 266 needs MAVLink 2
const uint32_t known_ids[] { 0, 22, 33, 76, 102, 111, 253, 266 };

// MAVLink's X.25 checksum
void x25_accumulate(uint8_t data, uint16_t &crc)
{
    uint8_t tmp = data ^ uint8_t(crc & 0xFF);
    tmp ^= uint8_t(tmp << 4);
    crc = (crc >> 8) ^ (uint16_t(tmp) << 8) ^ (uint16_t(tmp) << 3) ^ (tmp >> 4);
}

uint32_t rnd(uint32_t n)
{
    return n == 0 ? 0 : uint32_t(random()) % n;
}

void append_frame(std::vector<uint8_t> &out, uint8_t seq)
{
    const bool v1 = rnd(4) == 0;
    uint32_t msgid = known_ids[rnd(ARRAY_SIZE(known_ids))];
    const bool unknown = rnd(20) == 0;
    if (unknown) {
        msgid = 50000;
    }
    if (v1 && msgid > 255) {
        msgid = 0;
    }
    const mavlink_msg_entry_t *e = mavlink_get_msg_entry(msgid);
    const uint8_t max_len = (e != nullptr) ? e->max_msg_len : 40;
    const uint8_t len = (rnd(10) == 0) ? 0 : (rnd(10) == 0 ? max_len : rnd(max_len + 1));
    const bool sign = !v1 && rnd(4) == 0;

    std::vector<uint8_t> f;
    if (v1) {
        f = { MAVLINK_STX_MAVLINK1, len, seq, 1, 1, uint8_t(msgid) };
    } else {
        f = { MAVLINK_STX, len, uint8_t(sign ? MAVLINK_IFLAG_SIGNED : 0), 0, seq, 1, 1,
              uint8_t(msgid), uint8_t(msgid >> 8), uint8_t(msgid >> 16) };
    }
    for (uint8_t i = 0; i < len; i++) {
        f.push_back(rnd(256));
    }
    uint16_t crc = 0xFFFF;
    for (size_t i = 1; i < f.size(); i++) {
        x25_accumulate(f[i], crc);
    }
    x25_accumulate(e != nullptr ? e->crc_extra : 0, crc);
    f.push_back(crc & 0xFF);
    f.push_back(crc >> 8);
    if (sign) {
        for (uint8_t i = 0; i < MAVLINK_SIGNATURE_BLOCK_LEN; i++) {
            f.push_back(rnd(256));
        }
    }

    switch (rnd(12)) {
    case 0:  // a corrupted byte anywhere in the frame
        f[rnd(f.size())] ^= uint8_t(1 + rnd(255));
        break;
    case 1:  // cut short; the next frame follows
        f.resize(1 + rnd(f.size() - 1));
        break;
    default:
        break;
    }
    out.insert(out.end(), f.begin(), f.end());
}

std::vector<uint8_t> random_stream(size_t frames)
{
    std::vector<uint8_t> s;
    for (size_t i = 0; i < frames; i++) {
        if (rnd(5) == 0) {  // noise between frames, start bytes included
            const uint32_t n = 1 + rnd(20);
            for (uint32_t k = 0; k < n; k++) {
                const uint32_t r = rnd(10);
                s.push_back(r == 0 ? MAVLINK_STX : r == 1 ? MAVLINK_STX_MAVLINK1 : rnd(256));
            }
        }
        append_frame(s, uint8_t(i));
    }
    return s;
}

struct Parser {
    mavlink_message_t rx {};
    mavlink_status_t status {};
    std::vector<Event> events;

    // returns true when the byte completed a message a handler would see
    bool feed(uint8_t c, size_t index) {
        mavlink_message_t msg {};  // not filled in for every report
        mavlink_status_t st;
        const uint8_t framing = mavlink_frame_char_buffer(&rx, &status, c, &msg, &st);
        if (framing == MAVLINK_FRAMING_INCOMPLETE) {
            return false;
        }
        events.push_back(Event{ index, framing, msg.msgid, msg.seq, msg.len, msg.checksum });
        return framing == MAVLINK_FRAMING_OK;
    }
};

std::vector<Event> parse_bytewise(const std::vector<uint8_t> &s)
{
    Parser p;
    for (size_t i = 0; i < s.size(); i++) {
        p.feed(s[i], i);
    }
    return p.events;
}

/*
  the read planning of GCS_MAVLINK::update_receive(): bytes become
  available in random bursts (one call of update_receive() each), and
  each read is no longer than the rest of the frame, the buffer and
  what is available
 */
struct Planned {
    std::vector<Event> events;
    size_t reads;
    size_t handled_not_at_read_end;
};

Planned parse_planned(const std::vector<uint8_t> &s, bool all_available=false)
{
    Parser p;
    Planned out { {}, 0, 0 };
    size_t consumed = 0;
    while (consumed < s.size()) {
        const size_t nbytes = all_available ? s.size() - consumed : MIN(s.size() - consumed, size_t(1 + rnd(300)));
        uint8_t buf[64];
        uint16_t buf_len = 0;
        uint16_t buf_pos = 0;
        for (size_t i = 0; i < nbytes; i++) {
            if (buf_pos == buf_len) {
                uint16_t want = MIN(mavlink_frame_bytes_left(p.rx, p.status), uint16_t(sizeof(buf)));
                want = MIN(want, uint16_t(nbytes - i));
                memcpy(buf, &s[consumed], want);
                consumed += want;
                buf_len = want;
                buf_pos = 0;
                out.reads++;
            }
            const size_t index = consumed - buf_len + buf_pos;
            const uint8_t c = buf[buf_pos++];
            if (p.feed(c, index) && buf_pos != buf_len) {
                out.handled_not_at_read_end++;
            }
        }
    }
    out.events = p.events;
    return out;
}

}  // namespace

TEST(MAVLinkFrameReads, OutsideAPayloadOneByte)
{
    mavlink_message_t rx {};
    mavlink_status_t status {};
    EXPECT_EQ(mavlink_frame_bytes_left(rx, status), 1);
    status.parse_state = MAVLINK_PARSE_STATE_GOT_SEQ;
    EXPECT_EQ(mavlink_frame_bytes_left(rx, status), 1);
}

TEST(MAVLinkFrameReads, RestOfAFrame)
{
    mavlink_message_t rx {};
    mavlink_status_t status {};
    rx.len = 30;
    status.packet_idx = 10;
    status.parse_state = MAVLINK_PARSE_STATE_GOT_MSGID3;
    EXPECT_EQ(mavlink_frame_bytes_left(rx, status), 20 + 2);
    rx.incompat_flags = MAVLINK_IFLAG_SIGNED;
    EXPECT_EQ(mavlink_frame_bytes_left(rx, status), 20 + 2 + 13);
    status.parse_state = MAVLINK_PARSE_STATE_GOT_BAD_CRC1;
    EXPECT_EQ(mavlink_frame_bytes_left(rx, status), 1 + 13);
    status.parse_state = MAVLINK_PARSE_STATE_SIGNATURE_WAIT_BAD_CRC;
    status.signature_wait = 5;
    EXPECT_EQ(mavlink_frame_bytes_left(rx, status), 5);
}

TEST(MAVLinkFrameReads, SameFramesAsByteByByte)
{
    srandom(1);
    size_t frames = 0, bytes = 0, reads = 0;
    for (int run = 0; run < 3000; run++) {
        const std::vector<uint8_t> s = random_stream(1 + rnd(60));
        const std::vector<Event> expected = parse_bytewise(s);
        const Planned got = parse_planned(s);
        ASSERT_EQ(got.events.size(), expected.size()) << "run " << run;
        for (size_t i = 0; i < expected.size(); i++) {
            const Event &a = got.events[i], &b = expected[i];
            ASSERT_TRUE(a == b) << "run " << run << " event " << i
                << " got end=" << a.end << " framing=" << int(a.framing) << " msgid=" << a.msgid << " seq=" << int(a.seq) << " len=" << int(a.len) << " ck=" << a.checksum
                << " expected end=" << b.end << " framing=" << int(b.framing) << " msgid=" << b.msgid << " seq=" << int(b.seq) << " len=" << int(b.len) << " ck=" << b.checksum;
        }
        ASSERT_EQ(got.handled_not_at_read_end, 0U) << "run " << run;
        frames += expected.size();
        bytes += s.size();
        reads += got.reads;
    }
    EXPECT_GT(frames, 50000U);
    printf("%zu frames, %zu bytes, %zu reads (%.3f reads per byte)\n",
           frames, bytes, reads, double(reads) / bytes);
}

// a MAVLink 2 frame takes one read per header byte and one per 64 bytes of the rest
TEST(MAVLinkFrameReads, ReadsPerFrame)
{
    for (const uint8_t len : { 0, 20, 62, 117, 249 }) {
        std::vector<uint8_t> f { MAVLINK_STX, len, 0, 0, 0, 1, 1, 102, 0, 0 };
        f.resize(f.size() + len + MAVLINK_NUM_CHECKSUM_BYTES);
        const std::vector<uint8_t> s = f;
        const Planned got = parse_planned(s, true);
        const size_t rest = len + MAVLINK_NUM_CHECKSUM_BYTES;
        EXPECT_EQ(got.reads, 10 + (rest + 63) / 64) << "len " << int(len);
        EXPECT_EQ(got.events.size(), 1U);
    }
}

AP_GTEST_MAIN()
