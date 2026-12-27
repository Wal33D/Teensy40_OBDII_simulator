// Host test harness for the OBD-II simulator (`make test`).
//
// The firmware sources (ecu_sim.cpp, mode_registry.cpp, modes/*.cpp) are built
// unchanged with the host compiler against the fakes in test/fake. A test puts
// a request frame on the fake CAN bus, runs the simulator's own update() loop
// and reads the frames it sent back.
//
// Nothing here is part of the Teensy build: the Arduino IDE compiles only the
// sketch folder and src/, never test/.
#ifndef TEST_HARNESS_H
#define TEST_HARNESS_H

#include <sstream>
#include <string>
#include <vector>

#include <FlexCAN_T4.h>
#include "../ecu_sim.h"

// ---- simulator control -----------------------------------------------------

// Fresh simulator: init() run again, no DTC, no transfer in progress, driving
// simulation back in idle, bus empty. Only the clock (fake::now_ms) runs on.
// The test runner calls this before every test.
void sim_reset();

// One press of SW1 (first press sets the DTCs and stores the freeze frames,
// the next press takes the DTCs away), seen through update_buttons() like on the board.
void press_sw1();

// Run the simulator main loop for `ms` milliseconds of fake time.
void advance(uint32_t ms);

// ---- raw frames ------------------------------------------------------------

// "7E8 06 43 02 01 00 02 00 00": CAN id, then the 8 data bytes.
std::string frame_text(const CAN_message_t& frame);

// "43 02 01 00 02 00"
std::string hex(const std::vector<uint8_t>& bytes);

// Put one frame on the bus exactly as given (padded with 00 to 8 bytes), run
// update() once and return the frames the simulator sent. No flow control is
// answered, so a multi-frame reply stops after its first frame. The receive
// filters are passed by: update() sees any frame.
std::vector<CAN_message_t> send_raw(uint32_t id, const std::vector<uint8_t>& bytes);

// The same with a frame the test built itself (DLC below 8, 29-bit id, remote).
std::vector<CAN_message_t> send_raw(const CAN_message_t& frame);

// ---- a tester that follows ISO 15765-2 -------------------------------------

// One reassembled reply message from one ECU.
struct Reply {
    uint32_t id = 0;            // CAN id it came from (7E8, 7E9, 7EB)
    std::vector<uint8_t> data;  // payload: as many bytes as the PCI length says
    std::string error;          // not empty when the frames broke ISO 15765-2
};

struct Exchange {
    std::vector<CAN_message_t> frames;  // every frame the simulator sent, in order
    std::vector<Reply> replies;         // reassembled, in order of first frame

    // Number of replies from this CAN id.
    int count(uint32_t id) const;

    // Payload of the reply from this CAN id as hex text; "(no reply)" when the
    // ECU stayed silent, "(error: ...)" when the frames were not valid ISO-TP.
    std::string payload(uint32_t id) const;

    // Same reply as bytes (empty when there is none).
    std::vector<uint8_t> bytes(uint32_t id) const;
};

// An ECU has 50 ms to start its answer (P2 CAN, ISO 15765-4); a scanner that
// waits no longer than that misses a slower one.
const uint32_t MAX_ANSWER_MS = 50;

// Send an OBD request the way a scanner does: single frame with the length in
// byte 0, then collect the replies. The length in each reply's PCI decides how
// many bytes belong to it (padding is dropped), a first frame is answered with
// flow control "30 00 00" on the ECU's request id (reply id - 8), and
// consecutive frames must count up from 1. A single or first frame that comes
// more than MAX_ANSWER_MS after the request fails the test.
Exchange request(uint32_t id, const std::vector<uint8_t>& payload);

// ---- tiny test framework ---------------------------------------------------

struct TestRegistrar {
    TestRegistrar(const char* name, void (*fn)());
};

void test_fail(const char* file, int line, const std::string& message);

template <class T>
std::string to_text(const T& value) {
    std::ostringstream out;
    out << value;
    return out.str();
}

#define TEST(name)                                         \
    static void name();                                    \
    static TestRegistrar registrar_##name(#name, name);    \
    static void name()

#define CHECK(condition)                                                    \
    do {                                                                    \
        if (!(condition)) test_fail(__FILE__, __LINE__, "CHECK(" #condition ")"); \
    } while (0)

#define CHECK_EQ(actual, expected)                                          \
    do {                                                                    \
        std::string a_ = to_text(actual), e_ = to_text(expected);           \
        if (a_ != e_)                                                       \
            test_fail(__FILE__, __LINE__,                                   \
                      std::string(#actual) + "\n      got:      " + a_ +    \
                          "\n      expected: " + e_);                       \
    } while (0)

#endif  // TEST_HARNESS_H
