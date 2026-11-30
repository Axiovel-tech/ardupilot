/*
  GCS_MAVLINK::update_receive() against a scripted UART: the messages it
  hands to handle_message(), the bytes still in the UART when it does,
  a handler that re-enters it (as the scheduler's delay callback does),
  and its time budget.
 */
#include <AP_gtest.h>

#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS_Dummy.h>

#include <stdlib.h>
#include <string.h>
#include <vector>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

GCS_Dummy _gcs;

namespace {

class ScriptedUart : public AP_HAL::UARTDriver {
public:
    std::vector<uint8_t> data;
    size_t delivered;    // bytes that have arrived so far
    size_t pos;          // bytes read so far
    bool short_reads;    // reads may return less than asked for
    bool refuse_reads;   // reads return nothing although bytes are waiting
    uint32_t read_us;    // time each read takes

    void reset(const std::vector<uint8_t> &d) {
        data = d;
        delivered = 0;
        pos = 0;
        short_reads = false;
        refuse_reads = false;
        read_us = 0;
    }
    void deliver(size_t n) { delivered = MIN(data.size(), delivered + n); }
    size_t waiting() const { return delivered - pos; }

    bool is_initialized() override { return true; }
    bool tx_pending() override { return false; }
    uint32_t txspace() override { return 0; }

protected:
    uint32_t _available() override { return waiting(); }
    ssize_t _read(uint8_t *buf, uint16_t count) override {
        if (refuse_reads) {
            return 0;
        }
        if (read_us != 0) {
            const uint32_t t0 = AP_HAL::micros();
            while (AP_HAL::micros() - t0 < read_us) {
            }
        }
        size_t n = MIN(size_t(count), waiting());
        if (short_reads && n > 1) {
            n = 1 + size_t(random()) % n;
        }
        memcpy(buf, &data[pos], n);
        pos += n;
        return n;
    }
    void _begin(uint32_t, uint16_t, uint16_t) override {}
    void _end() override {}
    void _flush() override {}
    size_t _write(const uint8_t *, size_t size) override { return size; }
    bool _discard_input() override { return false; }
};

struct Handled {
    uint32_t msgid;
    uint8_t seq;
    size_t read_to;      // uart.pos when the message was handed over
};

class TestLink : public GCS_MAVLINK_Dummy {
public:
    TestLink(ScriptedUart &u) : GCS_MAVLINK_Dummy(u), uart(u) {
        chan = MAVLINK_COMM_0;
    }

    ScriptedUart &uart;
    std::vector<Handled> handled;
    uint8_t reenter_on_seq_mod = 0;  // re-enter update_receive() from every n-th message's handler
    uint32_t busy_us = 0;            // time each handler takes

    void packetReceived(const mavlink_status_t &, const mavlink_message_t &) override {}

    void handle_message(const mavlink_message_t &msg) override {
        handled.push_back(Handled{ msg.msgid, msg.seq, uart.pos });
        if (busy_us != 0) {
            const uint32_t t0 = AP_HAL::micros();
            while (AP_HAL::micros() - t0 < busy_us) {
            }
        }
        if (reenter_on_seq_mod != 0 && msg.seq % reenter_on_seq_mod == 0) {
            update_receive(1000000);
        }
    }
};

ScriptedUart uart;
TestLink *test_link;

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

// message ids without a target system, so routing keeps them all local
const uint32_t local_ids[] { 0, 22, 33, 102, 253 };

struct Frame {
    std::vector<uint8_t> bytes;
    bool good;
};

Frame make_frame(uint8_t seq, uint32_t msgid, uint8_t len, bool v1, bool sign, bool corrupt)
{
    const mavlink_msg_entry_t *e = mavlink_get_msg_entry(msgid);
    std::vector<uint8_t> f;
    if (v1) {
        f = { MAVLINK_STX_MAVLINK1, len, seq, 255, 190, uint8_t(msgid) };
    } else {
        f = { MAVLINK_STX, len, uint8_t(sign ? MAVLINK_IFLAG_SIGNED : 0), 0, seq, 255, 190,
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
    if (corrupt) {
        f[1 + rnd(f.size() - 1)] ^= uint8_t(1 + rnd(255));
    }
    return Frame{ f, e != nullptr && !corrupt };
}

std::vector<uint8_t> random_stream(size_t frames)
{
    std::vector<uint8_t> s;
    for (size_t i = 0; i < frames; i++) {
        if (rnd(5) == 0) {
            const uint32_t n = 1 + rnd(20);
            for (uint32_t k = 0; k < n; k++) {
                const uint32_t r = rnd(10);
                s.push_back(r == 0 ? MAVLINK_STX : r == 1 ? MAVLINK_STX_MAVLINK1 : rnd(256));
            }
        }
        const uint32_t msgid = local_ids[rnd(ARRAY_SIZE(local_ids))];
        const mavlink_msg_entry_t *e = mavlink_get_msg_entry(msgid);
        const uint8_t len = rnd(e->max_msg_len + 1);
        const bool v1 = rnd(4) == 0;
        Frame f = make_frame(uint8_t(i), msgid, len, v1, !v1 && rnd(4) == 0, rnd(10) == 0);
        if (rnd(12) == 0) {
            f.bytes.resize(1 + rnd(f.bytes.size() - 1));
        }
        s.insert(s.end(), f.bytes.begin(), f.bytes.end());
    }
    return s;
}

// what the stock byte-by-byte loop hands over: each good frame, and where it ends
std::vector<Handled> expected_bytewise(const std::vector<uint8_t> &s)
{
    std::vector<Handled> out;
    mavlink_message_t rx {};
    mavlink_status_t status {};
    for (size_t i = 0; i < s.size(); i++) {
        mavlink_message_t msg {};
        mavlink_status_t st;
        if (mavlink_frame_char_buffer(&rx, &status, s[i], &msg, &st) == MAVLINK_FRAMING_OK) {
            out.push_back(Handled{ msg.msgid, msg.seq, i + 1 });
        }
    }
    return out;
}

void fresh_link()
{
    delete test_link;
    test_link = new TestLink(uart);
}

void expect_same(const std::vector<Handled> &got, const std::vector<Handled> &want, int run)
{
    ASSERT_EQ(got.size(), want.size()) << "run " << run;
    for (size_t i = 0; i < want.size(); i++) {
        ASSERT_EQ(got[i].msgid, want[i].msgid) << "run " << run << " message " << i;
        ASSERT_EQ(got[i].seq, want[i].seq) << "run " << run << " message " << i;
    }
}

}  // namespace

// every good frame is handled once, in order, with nothing after it read yet
TEST(MAVLinkReceive, SameMessagesNothingReadAhead)
{
    srandom(2);
    for (int run = 0; run < 400; run++) {
        const std::vector<uint8_t> s = random_stream(1 + rnd(60));
        uart.reset(s);
        uart.short_reads = (run % 2) == 1;
        fresh_link();
        while (uart.pos < s.size()) {
            uart.deliver(1 + rnd(300));
            test_link->update_receive(1000000);
        }
        const std::vector<Handled> want = expected_bytewise(s);
        expect_same(test_link->handled, want, run);
        for (size_t i = 0; i < want.size(); i++) {
            ASSERT_EQ(test_link->handled[i].read_to, want[i].read_to) << "run " << run << " message " << i;
        }
    }
}

// a handler that re-enters update_receive(), as a delay callback does, sees the
// bytes after its message, and the outer call carries on after them
TEST(MAVLinkReceive, ReenteredFromAHandler)
{
    srandom(3);
    for (int run = 0; run < 200; run++) {
        const std::vector<uint8_t> s = random_stream(10 + rnd(50));
        uart.reset(s);
        fresh_link();
        test_link->reenter_on_seq_mod = 3;
        uart.deliver(s.size());
        test_link->update_receive(1000000);
        test_link->update_receive(1000000);
        expect_same(test_link->handled, expected_bytewise(s), run);
    }
}

// frames that never parse still let the time budget stop the loop, wherever
// the reads happen to end
TEST(MAVLinkReceive, BudgetOnFramesThatNeverParse)
{
    // 188: 200-byte frames, which put every read end at the same offsets modulo 100
    for (const uint8_t len : { 150, 186, 188, 220 }) {
        for (size_t lead = 0; lead < 100; lead += 7) {
            std::vector<uint8_t> s(lead, 0x55);
            for (int i = 0; i < 200; i++) {
                const Frame f = make_frame(uint8_t(i), 50000, len, false, false, false);  // unknown id
                s.insert(s.end(), f.bytes.begin(), f.bytes.end());
            }
            uart.reset(s);
            uart.read_us = 5;
            fresh_link();
            uart.deliver(s.size());
            test_link->update_receive(300);
            EXPECT_GT(uart.waiting(), 0U) << "len " << int(len) << " lead " << lead;
        }
    }
}

// a budget that runs out often, inside frames too, never loses a byte read
TEST(MAVLinkReceive, BudgetNeverDropsBytes)
{
    srandom(5);
    for (int run = 0; run < 40; run++) {
        const std::vector<uint8_t> s = random_stream(20 + rnd(40));
        uart.reset(s);
        uart.read_us = 5;
        fresh_link();
        uart.deliver(s.size());
        int calls = 0;
        while (uart.waiting() > 0 && calls < 100000) {
            test_link->update_receive(40);
            calls++;
        }
        EXPECT_GT(calls, 1);
        const std::vector<Handled> want = expected_bytewise(s);
        expect_same(test_link->handled, want, run);
        for (size_t i = 0; i < want.size(); i++) {
            ASSERT_EQ(test_link->handled[i].read_to, want[i].read_to) << "run " << run << " message " << i;
        }
    }
}

// slow handlers stop the loop between messages; the next call carries on
// and no byte read is lost
TEST(MAVLinkReceive, BudgetWithSlowHandlers)
{
    srandom(4);
    std::vector<uint8_t> s;
    for (int i = 0; i < 50; i++) {
        const Frame f = make_frame(uint8_t(i), 0, 9, false, false, false);
        s.insert(s.end(), f.bytes.begin(), f.bytes.end());
    }
    uart.reset(s);
    fresh_link();
    test_link->busy_us = 300;
    uart.deliver(s.size());
    test_link->update_receive(1000);
    EXPECT_GE(test_link->handled.size(), 1U);
    EXPECT_LE(test_link->handled.size(), 6U);
    EXPECT_EQ(uart.pos, test_link->handled.back().read_to);
    int calls = 1;
    while (uart.waiting() > 0 && calls < 1000) {
        test_link->update_receive(1000);
        calls++;
    }
    expect_same(test_link->handled, expected_bytewise(s), 0);
}

// a port that stops giving bytes (another reader took it) ends the loop
TEST(MAVLinkReceive, ReadReturnsNothing)
{
    const Frame f = make_frame(1, 0, 9, false, false, false);
    uart.reset(f.bytes);
    fresh_link();
    uart.deliver(f.bytes.size());
    uart.refuse_reads = true;
    test_link->update_receive(1000000);
    EXPECT_EQ(test_link->handled.size(), 0U);
    uart.refuse_reads = false;
    test_link->update_receive(1000000);
    EXPECT_EQ(test_link->handled.size(), 1U);
}

AP_GTEST_MAIN()
