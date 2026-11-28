#include <AP_gtest.h>

#include <stdint.h>
#include <string.h>

#include <memory>
#include <vector>

#include "../TagLog_Frame.h"
#include "taglog_vectors.h"

namespace {

struct Decoded {
    std::vector<taglog_packet> packets;
    uint8_t bad;
    uint8_t unknown;
};

// The frame is copied to a heap buffer of exactly its length, so that a read
// past its end is one the address sanitizer sees.
class Frame {
public:
    Frame(const uint8_t *bytes, uint16_t size) : data(new uint8_t[size]), length(size)
    {
        if (size != 0) {
            memcpy(data.get(), bytes, size);
        }
    }

    Decoded decode() const
    {
        Decoded out {};
        taglog_frame frame;
        if (taglog_frame_open(&frame, data.get(), length)) {
            taglog_packet packet;
            while (taglog_frame_next(&frame, &packet)) {
                out.packets.push_back(packet);
                EXPECT_LE(out.packets.size(), length) << "the reader does not advance";
                if (out.packets.size() > length) {
                    break;
                }
            }
        }
        out.bad = frame.bad;
        out.unknown = frame.unknown;
        return out;
    }

    bool inside(const taglog_packet &packet) const
    {
        return packet.payload >= data.get() && packet.payload + packet.length <= data.get() + length;
    }

private:
    std::unique_ptr<uint8_t[]> data;
    uint16_t length;
};

void expect_within_frame(const Frame &frame)
{
    const Decoded decoded = frame.decode();
    for (const taglog_packet &packet : decoded.packets) {
        EXPECT_TRUE(frame.inside(packet)) << "type " << unsigned(packet.type);
    }
}

uint32_t next_random(uint32_t &state)
{
    state ^= state << 13;
    state ^= state >> 17;
    state ^= state << 5;
    return state;
}

}  // namespace

// Catches a wrong payload length or TimeUS flag in the layout table, a packet
// read at the wrong offset, and a refusal rule that differs from the contract.
TEST(TagLog, ContractVectors)
{
    for (const taglog_vector &vector : taglog_vectors) {
        SCOPED_TRACE(vector.name);
        const Frame frame(vector.data, vector.length);
        const Decoded decoded = frame.decode();
        EXPECT_EQ(decoded.bad, vector.bad);
        EXPECT_EQ(decoded.unknown, vector.unknown);
        ASSERT_EQ(decoded.packets.size(), vector.record_count);
        for (uint8_t i = 0; i < vector.record_count; i++) {
            const taglog_packet &packet = decoded.packets[i];
            const taglog_vector_record &expected = vector.records[i];
            EXPECT_EQ(packet.type, expected.type);
            EXPECT_EQ(packet.time_us, expected.time_us);
            ASSERT_EQ(packet.length, expected.length);
            EXPECT_EQ(memcmp(packet.payload, expected.payload, expected.length), 0) << "record " << unsigned(i);
        }
    }
}

// Catches an off-by-one in "the packet fits in what is left of the frame" and
// in the 249-byte limit of LOGGING_DATA.data.
TEST(TagLog, FrameLimits)
{
    uint8_t data[TAGLOG_DATA_MAX + 1] {};
    data[0] = TAGLOG_MARKER;
    data[1] = 1;  // TGEP, padded with extra bytes up to the last byte of the frame
    data[2] = TAGLOG_DATA_MAX - 3;

    const Decoded full = Frame(data, TAGLOG_DATA_MAX).decode();
    ASSERT_EQ(full.packets.size(), 1U);
    EXPECT_EQ(full.packets[0].length, 30);
    EXPECT_EQ(full.bad, 0);

    data[2] = TAGLOG_DATA_MAX - 2;
    const Decoded overrun = Frame(data, TAGLOG_DATA_MAX).decode();
    EXPECT_EQ(overrun.packets.size(), 0U);
    EXPECT_EQ(overrun.bad, 1);

    const Decoded too_long = Frame(data, TAGLOG_DATA_MAX + 1).decode();
    EXPECT_EQ(too_long.packets.size(), 0U);
    EXPECT_EQ(too_long.bad, 1);
}

// Catches a read past the end of the frame (a length byte read when only the
// type byte is left, a length trusted beyond the frame, an offset that wraps):
// every truncation of every vector, then random frames.
TEST(TagLog, NeverReadsOutsideTheFrame)
{
    for (const taglog_vector &vector : taglog_vectors) {
        for (uint16_t length = 0; length <= vector.length; length++) {
            expect_within_frame(Frame(vector.data, length));
        }
    }

    uint32_t state = 0x1234567;
    uint8_t data[TAGLOG_DATA_MAX];
    for (uint32_t n = 0; n < 200000; n++) {
        const uint16_t length = next_random(state) % (TAGLOG_DATA_MAX + 1);
        for (uint16_t i = 0; i < length; i++) {
            data[i] = next_random(state);
        }
        if (length > 0 && n % 2 == 0) {
            // packets with plausible types and lengths, so most frames get past the marker and the first packet
            data[0] = TAGLOG_MARKER;
            for (uint16_t at = 1; at + 1 < length; at += 2 + data[at + 1]) {
                data[at] = next_random(state) % (TAGLOG_TYPE_LAST + 3);
                data[at + 1] = next_random(state) % 72;
            }
        }
        expect_within_frame(Frame(data, length));
    }
}

AP_GTEST_MAIN()
