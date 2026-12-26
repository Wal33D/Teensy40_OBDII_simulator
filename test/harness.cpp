// Host test harness: simulator control, an ISO 15765-2 tester and the test runner.
#include "harness.h"

#include <cstdio>
#include <cstring>
#include <map>

// The sketch (.ino) owns these on the Teensy; on the host the harness does.
ecu_t ecu;
uint16_t flash_led_tick = 0;

// ---- simulator control -----------------------------------------------------

void sim_reset() {
    fake::bus.to_ecu.clear();
    fake::bus.from_ecu.clear();
    fake::bus.sent_ms.clear();
    memset(fake::pin_level, 0, sizeof(fake::pin_level));
    memset(fake::button_press, 0, sizeof(fake::button_press));
    fake::random_offset = 0;

    memset(isotp_tx, 0, sizeof(isotp_tx));  // state 0 = ISOTP_IDLE, for every ECU

    ecu_sim.init(500000);
}

void press_sw1() {
    fake::button_press[SW1] = true;
    ecu_sim.update_buttons();
}

void advance(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
        ecu_sim.update();
        fake::now_ms += 1;
    }
}

// ---- raw frames ------------------------------------------------------------

std::string frame_text(const CAN_message_t& frame) {
    char text[40];
    snprintf(text, sizeof(text), "%03X %02X %02X %02X %02X %02X %02X %02X %02X",
             (unsigned)frame.id, frame.buf[0], frame.buf[1], frame.buf[2], frame.buf[3],
             frame.buf[4], frame.buf[5], frame.buf[6], frame.buf[7]);
    return text;
}

std::string hex(const std::vector<uint8_t>& bytes) {
    std::string text;
    char one[4];
    for (size_t i = 0; i < bytes.size(); i++) {
        snprintf(one, sizeof(one), i ? " %02X" : "%02X", bytes[i]);
        text += one;
    }
    return text;
}

static CAN_message_t make_frame(uint32_t id, const std::vector<uint8_t>& bytes) {
    CAN_message_t frame;
    frame.id = id;
    frame.len = 8;
    for (size_t i = 0; i < bytes.size() && i < 8; i++) frame.buf[i] = bytes[i];
    return frame;
}

std::vector<CAN_message_t> send_raw(uint32_t id, const std::vector<uint8_t>& bytes) {
    return send_raw(make_frame(id, bytes));
}

std::vector<CAN_message_t> send_raw(const CAN_message_t& frame) {
    size_t seen = fake::bus.from_ecu.size();
    fake::bus.to_ecu.push_back(frame);
    ecu_sim.update();
    fake::now_ms += 1;
    return std::vector<CAN_message_t>(fake::bus.from_ecu.begin() + seen, fake::bus.from_ecu.end());
}

// ---- a tester that follows ISO 15765-2 -------------------------------------

int Exchange::count(uint32_t id) const {
    int n = 0;
    for (const Reply& reply : replies)
        if (reply.id == id) n++;
    return n;
}

std::string Exchange::payload(uint32_t id) const {
    for (const Reply& reply : replies) {
        if (reply.id != id) continue;
        if (!reply.error.empty()) return "(error: " + reply.error + ")";
        return hex(reply.data);
    }
    return "(no reply)";
}

std::vector<uint8_t> Exchange::bytes(uint32_t id) const {
    for (const Reply& reply : replies)
        if (reply.id == id) return reply.data;
    return {};
}

namespace {

// A multi-frame reply that is still arriving.
struct Reassembly {
    size_t reply_index;   // slot in Exchange::replies
    size_t total;         // length announced by the first frame
    uint8_t next_seq;     // sequence number the next consecutive frame must carry
};

}  // namespace

Exchange request(uint32_t id, const std::vector<uint8_t>& payload) {
    std::vector<uint8_t> single_frame;
    single_frame.push_back((uint8_t)payload.size());
    single_frame.insert(single_frame.end(), payload.begin(), payload.end());

    Exchange exchange;
    std::map<uint32_t, Reassembly> open;
    size_t seen = fake::bus.from_ecu.size();
    uint32_t asked_ms = fake::now_ms;
    fake::bus.to_ecu.push_back(make_frame(id, single_frame));

    // 400 ms of fake time is far more than any reply here needs (at most
    // three ECUs sending seven frames each, one frame per millisecond).
    for (int step = 0; step < 400; step++) {
        ecu_sim.update();
        fake::now_ms += 1;

        for (; seen < fake::bus.from_ecu.size(); seen++) {
            const CAN_message_t frame = fake::bus.from_ecu[seen];
            exchange.frames.push_back(frame);
            uint8_t pci = frame.buf[0] >> 4;
            uint8_t low = frame.buf[0] & 0x0F;

            uint32_t waited_ms = fake::bus.sent_ms[seen] - asked_ms;
            if (pci <= 0x1 && waited_ms > MAX_ANSWER_MS)
                test_fail(__FILE__, __LINE__, frame_text(frame) + " came " + to_text(waited_ms) +
                          " ms after the request, the limit is " + to_text(MAX_ANSWER_MS));

            if (pci == 0x0) {  // single frame
                Reply reply;
                reply.id = frame.id;
                if (low == 0 || low > 7) {
                    reply.error = "single frame with length " + to_text((int)low);
                } else {
                    reply.data.assign(frame.buf + 1, frame.buf + 1 + low);
                }
                exchange.replies.push_back(reply);
            } else if (pci == 0x1) {  // first frame
                Reply reply;
                reply.id = frame.id;
                size_t total = ((size_t)low << 8) | frame.buf[1];
                if (total < 8) {
                    reply.error = "first frame announces only " + to_text(total) + " bytes";
                } else {
                    reply.data.assign(frame.buf + 2, frame.buf + 8);
                    open[frame.id] = Reassembly{exchange.replies.size(), total, 1};
                    // Flow control: continue, no block limit, no separation time.
                    fake::bus.to_ecu.push_back(make_frame(frame.id - 8, {0x30, 0x00, 0x00}));
                }
                exchange.replies.push_back(reply);
            } else if (pci == 0x2) {  // consecutive frame
                auto it = open.find(frame.id);
                if (it == open.end()) {
                    Reply reply;
                    reply.id = frame.id;
                    reply.error = "consecutive frame without a first frame";
                    exchange.replies.push_back(reply);
                    continue;
                }
                Reassembly& state = it->second;
                Reply& reply = exchange.replies[state.reply_index];
                if (low != state.next_seq) {
                    reply.error = "consecutive frame " + to_text((int)low) + ", expected " +
                                  to_text((int)state.next_seq);
                    open.erase(it);
                    continue;
                }
                state.next_seq = (state.next_seq + 1) & 0x0F;
                for (int i = 1; i < 8 && reply.data.size() < state.total; i++)
                    reply.data.push_back(frame.buf[i]);
                if (reply.data.size() >= state.total) open.erase(it);
            }
        }
    }

    for (auto& entry : open) {
        Reply& reply = exchange.replies[entry.second.reply_index];
        reply.error = "incomplete: " + to_text(reply.data.size()) + " of " +
                      to_text(entry.second.total) + " bytes arrived";
    }
    return exchange;
}

// ---- tiny test framework ---------------------------------------------------

namespace {

struct TestCase {
    const char* name;
    void (*fn)();
};

std::vector<TestCase>& test_list() {
    static std::vector<TestCase> tests;
    return tests;
}

int failures_in_current_test = 0;

}  // namespace

TestRegistrar::TestRegistrar(const char* name, void (*fn)()) {
    test_list().push_back(TestCase{name, fn});
}

void test_fail(const char* file, int line, const std::string& message) {
    failures_in_current_test++;
    printf("    %s:%d: %s\n", file, line, message.c_str());
}

// Runs every test, or only those whose name contains the first argument.
int main(int argc, char** argv) {
    const char* filter = argc > 1 ? argv[1] : "";
    int run = 0, failed = 0;

    for (const TestCase& test : test_list()) {
        if (!strstr(test.name, filter)) continue;
        sim_reset();
        failures_in_current_test = 0;
        test.fn();
        run++;
        if (failures_in_current_test) {
            failed++;
            printf("FAIL  %s\n", test.name);
        } else {
            printf("ok    %s\n", test.name);
        }
    }

    printf("\n%d tests, %d failed\n", run, failed);
    return failed ? 1 : 0;
}
