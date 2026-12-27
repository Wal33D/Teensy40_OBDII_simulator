// Service 01 (current data), SAE J1979.
#include "harness.h"

namespace {

// True when the engine ECU sends a positive answer (41 <pid> ...) to 01 <pid>.
bool engine_answers(uint8_t pid) {
    Exchange x = request(0x7DF, {0x01, pid});
    std::vector<uint8_t> reply = x.bytes(0x7E8);
    return reply.size() >= 3 && reply[0] == 0x41 && reply[1] == pid;
}

// PID and data bytes of the engine's answer to a one-PID request ("0C 09 7C"),
// a single frame. Takes 1 ms.
std::vector<uint8_t> pid_and_data(uint8_t pid) {
    for (const CAN_message_t& frame : send_raw(0x7DF, {0x02, 0x01, pid}))
        if (frame.id == 0x7E8) return std::vector<uint8_t>(frame.buf + 2, frame.buf + 1 + frame.buf[0]);
    return {};
}

// What one message for several PIDs has to be: 41, then PID and data of each.
// The values step every 100 ms while they are polled. The first poll here takes
// a step, so a request sent right after this call still gets the same values.
std::string batch_of(std::initializer_list<uint8_t> pids) {
    advance(101);
    std::vector<uint8_t> expected = {0x41};
    for (uint8_t pid : pids) {
        std::vector<uint8_t> part = pid_and_data(pid);
        expected.insert(expected.end(), part.begin(), part.end());
    }
    return hex(expected);
}

// Vehicle speed (01 0D) as the next poll sees it, at least 100 ms after the
// last one so the driving simulation takes one step.
int next_speed() {
    advance(101);
    std::vector<CAN_message_t> sent = send_raw(0x7DF, {0x02, 0x01, 0x0D});
    if (sent.size() != 1 || sent[0].buf[2] != 0x0D) return -1;
    return sent[0].buf[3];
}

// What the engine ECU has to send for one PID: the number of data bytes
// (SAE J1979) and the lowest and highest value, read high byte first.
struct PidData {
    uint8_t pid;
    int bytes;
    uint32_t low, high;
};

// PIDs with the same answer in every driving state (no fault, nothing cleared).
const PidData fixed_pids[] = {
    {0x00, 4, 0xBFBFB893, 0xBFBFB893}, {0x01, 4, 0x0007E500, 0x0007E500},
    {0x03, 2, 0x0200, 0x0200},         {0x05, 1, 0x87, 0x87},      // 95 C
    {0x06, 1, 0x7F, 0x7F},             {0x07, 1, 0x83, 0x83},
    {0x08, 1, 0x7F, 0x7F},             {0x09, 1, 0x7B, 0x7B},
    {0x0B, 1, 0x21, 0x21},             {0x0E, 1, 0x8C, 0x8C},      // 33 kPa, 6 degrees
    {0x0F, 1, 0x65, 0x65},             {0x13, 1, 0x33, 0x33},      // 61 C
    {0x1C, 1, 0x03, 0x03},             {0x1F, 2, 10926, 10926},    // seconds
    {0x20, 4, 0xA007F119, 0xA007F119}, {0x21, 2, 0, 0},
    {0x23, 2, 40, 40},                 {0x2E, 1, 0x79, 0x79},      // 400 kPa
    {0x2F, 1, 0x39, 0x39},             {0x30, 1, 255, 255},        // 22.4 %
    {0x31, 2, 65535, 65535},           {0x32, 2, 0xFDDD, 0xFDDD},
    {0x33, 1, 98, 98},                 {0x34, 4, 0x80A78000, 0x80A78000},
    {0x38, 4, 0x80377FFD, 0x80377FFD}, {0x3C, 2, 0x117F, 0x117F},
    {0x3D, 2, 0x117E, 0x117E},         {0x40, 4, 0xFED08500, 0xFED08500},
    {0x41, 4, 0x0005E424, 0x0005E424}, {0x42, 2, 13311, 13311},    // 13.311 V
    {0x43, 2, 0x002D, 0x002D},         {0x44, 2, 0x7FFF, 0x7FFF},
    {0x46, 1, 0x4E, 0x4E},             {0x49, 1, 0x11, 0x11},      // 38 C
    {0x4A, 1, 0x11, 0x11},             {0x51, 1, 0x01, 0x01},
    {0x56, 1, 0x7E, 0x7E},             {0x58, 1, 0x7F, 0x7F},
};

// The driving states in the order of random(0, 5), with the range of load
// (04), engine speed (0C, 1/4 RPM), road speed (0D) and the throttle (11).
struct DrivingState {
    const char* name;
    uint32_t load_low, load_high, rpm_low, rpm_high, speed_low, speed_high, throttle;
};
const DrivingState driving_states[] = {
    {"idle",         59, 63,   2428, 2477, 0, 0,   0x1E},
    {"city",         75, 89,   3950, 4099, 15, 49, 0x40},
    {"accelerating", 118, 137, 7100, 7399, 2, 81,  0x80},
    {"highway",      91, 100,  6350, 6449, 77, 79, 0x4A},
    {"braking",      32, 32,   2368, 6449, 0, 79,  0x00},
};

// Every PID the engine answers, with what it may send in this driving state.
std::vector<PidData> pid_table(const DrivingState& state) {
    std::vector<PidData> table(std::begin(fixed_pids), std::end(fixed_pids));
    uint32_t throttle = state.throttle;
    table.push_back({0x04, 1, state.load_low, state.load_high});
    table.push_back({0x0C, 2, state.rpm_low, state.rpm_high});
    table.push_back({0x0D, 1, state.speed_low, state.speed_high});
    table.push_back({0x10, 2, state.rpm_low / 16 - 5, state.rpm_high / 16 + 5});
    table.push_back({0x11, 1, throttle, throttle});
    table.push_back({0x45, 1, throttle / 4, throttle / 4});
    table.push_back({0x47, 1, throttle, throttle});
    table.push_back({0x4C, 1, throttle / 2, throttle / 2});
    // 0.35 to 0.55 V, the second byte FF: no trim from this sensor
    table.push_back({0x14, 2, 0x46FF, 0x6DFF});
    table.push_back({0x15, 2, 0x46FF, 0x6DFF});
    table.push_back({0x19, 2, 0x4BFF, 0x72FF});
    return table;
}

// The engine's answer to one request, a single frame, one update() later.
// Unlike request() this takes 1 ms, so many polls fit into one driving state.
CAN_message_t poll_engine(const std::vector<uint8_t>& single_frame) {
    for (const CAN_message_t& frame : send_raw(0x7DF, single_frame))
        if (frame.id == 0x7E8) return frame;
    return CAN_message_t{};
}

void check_pid(const PidData& expected, const char* state) {
    CAN_message_t frame = poll_engine({0x02, 0x01, expected.pid});
    bool ok = frame.id == 0x7E8 && frame.buf[0] == 2 + expected.bytes && frame.buf[1] == 0x41 &&
              frame.buf[2] == expected.pid;
    uint32_t value = 0;
    for (int i = 3; i < 8; i++) {
        if (i < 3 + expected.bytes) value = (value << 8) | frame.buf[i];
        else ok = ok && frame.buf[i] == 0x00;  // padding
    }
    ok = ok && value >= expected.low && value <= expected.high;
    if (expected.pid == 0x14 || expected.pid == 0x15 || expected.pid == 0x19)
        ok = ok && (value & 0xFF) == 0xFF;
    if (!ok)
        test_fail(__FILE__, __LINE__, "PID " + hex({expected.pid}) + ", " + state + ": " +
                  frame_text(frame) + "\n      expected: " + to_text(expected.bytes) +
                  " data bytes, value " + to_text(expected.low) + " to " + to_text(expected.high));
}

}  // namespace

// The bitmap test below only asks whether 41 <pid> comes back. Here: as many
// data bytes as J1979 gives the PID, in the right order, with a plausible value,
// at both ends of the random range in each driving state.
TEST(mode_01_every_pid_has_its_length_and_value_in_every_driving_state) {
    // The table has to know every PID the bitmaps announce.
    for (int base : {0x00, 0x20, 0x40}) {
        CAN_message_t bitmap = poll_engine({0x02, 0x01, (uint8_t)base});
        for (int offset = 1; offset <= 0x20; offset++) {
            if (!(bitmap.buf[3 + (offset - 1) / 8] & (0x80 >> ((offset - 1) % 8)))) continue;
            int entries = 0;
            for (const PidData& entry : pid_table(driving_states[0]))
                if (entry.pid == base + offset) entries++;
            if (entries != 1)
                test_fail(__FILE__, __LINE__, "PID " + hex({(uint8_t)(base + offset)}) + " has " +
                          to_text(entries) + " entries in the table");
        }
    }

    for (int state = 0; state < 5; state++) {
        fake::random_offset = state;
        advance(10001);
        next_speed();  // the simulation goes into this state for 10 s

        for (int step = 0; step < 12; step++) {
            fake::random_offset = (step % 2) ? 1000 : 0;  // highest and lowest random()
            advance(101);
            for (const PidData& entry : pid_table(driving_states[state]))
                check_pid(entry, driving_states[state].name);

            // Air flow follows engine speed: 1/16 of the value, 5 more or less.
            CAN_message_t both = poll_engine({0x03, 0x01, 0x0C, 0x10});
            int rpm = (both.buf[3] << 8) | both.buf[4], maf = (both.buf[6] << 8) | both.buf[7];
            CHECK_EQ((int)both.buf[0], 7);
            if (maf < rpm / 16 - 5 || maf > rpm / 16 + 5)
                test_fail(__FILE__, __LINE__, std::string(driving_states[state].name) +
                          ": air flow " + to_text(maf) + " at engine speed " + to_text(rpm));
        }
    }
}

// init() puts the driving simulation back to its start as well: what a test
// sees does not depend on the tests before it, and each one can run alone.
TEST(mode_01_driving_simulation_starts_again_with_init) {
    fake::random_offset = 3;  // highway
    advance(10001);
    CHECK_EQ(next_speed(), 79);
    advance(10001);  // the next poll would pick a new state and new values

    sim_reset();
    fake::random_offset = 3;
    // The values of init(), and no step in the first 100 ms
    CHECK_EQ(frame_text(poll_engine({0x03, 0x01, 0x0C, 0x0D})), "7E8 06 41 0C 09 90 0D 00 00");
    advance(98);
    CHECK_EQ(frame_text(poll_engine({0x03, 0x01, 0x0C, 0x0D})), "7E8 06 41 0C 09 90 0D 00 00");
    // Idle for 10 s from init() on, then the state random() picks
    CHECK_EQ(next_speed(), 0);
    advance(9600);
    CHECK_EQ(next_speed(), 0);
    CHECK_EQ(next_speed(), 79);
}

// The driving simulation picks a new state every 10 s with random(0, 5):
// 0 idle, 1 city, 2 accelerating, 3 highway, 4 braking. Braking takes 3 km/h
// off per step; from a speed that is not a multiple of 3 it has to stop at 0.
TEST(mode_01_speed_stops_at_zero_while_braking) {
    fake::random_offset = 3;  // highway
    advance(10001);
    int speed = next_speed();
    CHECK_EQ(speed, 79);

    fake::random_offset = 4;  // braking, and braking again after each 10 s
    advance(10001);
    for (int step = 0; step < 40; step++) {
        int now = next_speed();
        if (now > speed)
            test_fail(__FILE__, __LINE__, "speed went from " + to_text(speed) + " to " +
                      to_text(now) + " km/h while braking");
        speed = now;
    }
    CHECK_EQ(speed, 0);
}

// A scanner polls only the PIDs the bitmaps claim, so each bitmap (01 00,
// 01 20, 01 40) has to match what the handler answers, PID by PID.
TEST(mode_01_supported_pid_bitmaps_match_what_is_answered) {
    CHECK_EQ(request(0x7DF, {0x01, 0x00}).payload(0x7E8), "41 00 BF BF B8 93");

    for (int base : {0x00, 0x20, 0x40}) {
        std::vector<uint8_t> bitmap = request(0x7DF, {0x01, (uint8_t)base}).bytes(0x7E8);
        CHECK_EQ(bitmap.size(), 6);
        if (bitmap.size() != 6) return;
        for (int offset = 1; offset <= 0x20; offset++) {
            uint8_t pid = (uint8_t)(base + offset);
            bool claimed = bitmap[2 + (offset - 1) / 8] & (0x80 >> ((offset - 1) % 8));
            bool answered = engine_answers(pid);
            if (claimed != answered) {
                test_fail(__FILE__, __LINE__, "PID " + hex({pid}) +
                          (claimed ? " is in the bitmap but not answered"
                                   : " is answered but not in the bitmap"));
            }
        }
    }
}

// The same for the transmission ECU (7E9): it answers exactly the data PIDs
// its own 01 00 bitmap claims (04 calculated load, 05 coolant temperature).
TEST(mode_01_transmission_answers_the_pids_its_bitmap_claims) {
    std::vector<uint8_t> bitmap = request(0x7DF, {0x01, 0x00}).bytes(0x7E9);
    CHECK_EQ(hex(bitmap), "41 00 18 00 00 00");
    if (bitmap.size() != 6) return;

    for (int pid = 0x01; pid < 0x20; pid++) {
        bool claimed = bitmap[2 + (pid - 1) / 8] & (0x80 >> ((pid - 1) % 8));
        Exchange x = request(0x7DF, {0x01, (uint8_t)pid});
        std::vector<uint8_t> reply = x.bytes(0x7E9);
        bool answered = reply.size() >= 3 && reply[0] == 0x41 && reply[1] == pid;
        if (claimed != answered) {
            test_fail(__FILE__, __LINE__, "7E9: PID " + hex({(uint8_t)pid}) +
                      (claimed ? " is in the bitmap but not answered"
                               : " is answered but not in the bitmap"));
        }
    }

    // Both ECUs report the same engine: same value, one frame each.
    Exchange x = request(0x7DF, {0x01, 0x05});
    CHECK_EQ(x.frames.size(), 2);
    CHECK_EQ(frame_text(x.frames.at(0)), "7E8 03 41 05 87 00 00 00 00");
    CHECK_EQ(frame_text(x.frames.at(1)), "7E9 03 41 05 87 00 00 00 00");
    x = request(0x7DF, {0x01, 0x04});
    CHECK_EQ(x.payload(0x7E9), x.payload(0x7E8));
    CHECK_EQ(x.bytes(0x7E9).size(), 3);
}

// In a request for several PIDs each ECU puts the ones it supports in its own message.
TEST(mode_01_batch_gets_the_transmission_pids_from_7E9) {
    std::string expected = batch_of({0x0C, 0x05, 0x04});
    Exchange x = request(0x7DF, {0x01, 0x0C, 0x05, 0x04});
    CHECK_EQ(x.replies.size(), 2);
    CHECK_EQ(x.payload(0x7E8), expected);
    std::vector<uint8_t> tcm = x.bytes(0x7E9);
    CHECK_EQ(tcm.size(), 5);  // 41 05 tt 04 ll
    tcm.resize(2);
    CHECK_EQ(hex(tcm), "41 05");
}

// On CAN an ECU does not answer a PID it does not support: no negative
// response, the scanner times out and shows NO DATA.
TEST(mode_01_unsupported_pid_gets_no_reply) {
    CHECK_EQ(request(0x7DF, {0x01, 0x02}).frames.size(), 0);
    CHECK_EQ(request(0x7DF, {0x01, 0x78}).frames.size(), 0);
    CHECK_EQ(request(0x7DF, {0x01, 0x60}).frames.size(), 0);  // next bitmap after 01 40
    CHECK_EQ(request(0x7E0, {0x01, 0x02}).frames.size(), 0);  // same on the engine's own id
}

// SAE J1979 on CAN: one service 01 request may carry up to six PIDs and the
// ECU answers all the ones it supports in one message: 41 PID data PID data ...
TEST(mode_01_two_pids_are_answered_in_one_single_frame) {
    std::string expected = batch_of({0x0C, 0x0D});
    Exchange x = request(0x7DF, {0x01, 0x0C, 0x0D});
    CHECK_EQ(x.frames.size(), 1);
    CHECK_EQ(x.payload(0x7E8), expected);
    CHECK_EQ((int)x.frames.at(0).buf[0], 0x06);  // 41 0C hh ll 0D ss
}

TEST(mode_01_six_pids_are_answered_in_one_multi_frame_message) {
    std::string expected = batch_of({0x0C, 0x0D, 0x05, 0x04, 0x11, 0x0F});
    Exchange x = request(0x7DF, {0x01, 0x0C, 0x0D, 0x05, 0x04, 0x11, 0x0F});
    CHECK_EQ(x.count(0x7E8), 1);
    CHECK_EQ(x.payload(0x7E9).substr(0, 5), "41 05");  // the transmission's own two PIDs
    CHECK_EQ(x.payload(0x7E8), expected);
    CHECK_EQ(x.bytes(0x7E8).size(), 14);
    CHECK_EQ(frame_text(x.frames.at(0)).substr(0, 15), "7E8 10 0E 41 0C");
}

TEST(mode_01_unsupported_pids_in_a_batch_are_left_out) {
    std::string expected = batch_of({0x0C, 0x0D});
    CHECK_EQ(request(0x7DF, {0x01, 0x0C, 0x02, 0x0D}).payload(0x7E8), expected);
    CHECK_EQ(request(0x7DF, {0x01, 0x02, 0x0A}).frames.size(), 0);  // none supported: silence
}

// 7E9 does not announce PID 20 (bit 0 of the last byte of 41 00 18 00 00 00),
// so it has no 01 20 or 01 40 bitmap to send. J1979: an ECU answers only the
// PIDs it supports; an all-zero bitmap would announce a range with nothing in it.
TEST(mode_01_transmission_is_silent_for_the_bitmaps_it_does_not_announce) {
    std::vector<uint8_t> bitmap = request(0x7DF, {0x01, 0x00}).bytes(0x7E9);
    CHECK_EQ(hex(bitmap), "41 00 18 00 00 00");
    if (bitmap.size() != 6) return;
    CHECK_EQ(bitmap[5] & 0x01, 0);  // PID 20 not supported

    for (uint8_t pid : {0x20, 0x40}) {
        Exchange all = request(0x7DF, {0x01, pid});
        CHECK_EQ(all.replies.size(), 1);
        CHECK_EQ(all.count(0x7E8), 1);
        CHECK_EQ(all.payload(0x7E9), "(no reply)");
        CHECK_EQ(request(0x7E1, {0x01, pid}).frames.size(), 0);
    }
    // The engine announces PID 20 and PID 40 and goes on answering them.
    CHECK_EQ(request(0x7E0, {0x01, 0x20}).payload(0x7E8), "41 20 A0 07 F1 19");
    CHECK_EQ(request(0x7E0, {0x01, 0x40}).payload(0x7E8), "41 40 FE D0 85 00");
}

// In a batch each ECU leaves out the PIDs it does not support: the engine
// sends its three bitmaps, the transmission only the one it has (01 00).
TEST(mode_01_batched_bitmaps_come_from_the_ecus_that_have_them) {
    Exchange x = request(0x7DF, {0x01, 0x00, 0x20, 0x40});
    CHECK_EQ(x.replies.size(), 2);
    CHECK_EQ(x.payload(0x7E8), "41 00 BF BF B8 93 20 A0 07 F1 19 40 FE D0 85 00");
    CHECK_EQ(x.payload(0x7E9), "41 00 18 00 00 00");
    CHECK_EQ(request(0x7DF, {0x01, 0x20, 0x40}).replies.size(), 1);  // engine only
}

TEST(mode_01_batch_with_long_engine_and_short_transmission_answer) {
    std::string expected = batch_of({0x00, 0x0C});
    Exchange x = request(0x7DF, {0x01, 0x00, 0x0C});
    CHECK_EQ(x.payload(0x7E8), expected);              // 9 bytes: multi-frame
    CHECK_EQ(x.payload(0x7E9), "41 00 18 00 00 00");   // 6 bytes: single frame
}

TEST(mode_01_one_pid_requests_are_answered_as_before) {
    // The ordinary request: one single frame per PID, nothing collected.
    Exchange x = request(0x7DF, {0x01, 0x0D});
    CHECK_EQ(x.frames.size(), 1);
    CHECK_EQ((int)x.frames.at(0).buf[0], 0x03);

    // A length byte above 7 is not a valid single frame: no answer.
    CHECK_EQ(send_raw(0x7DF, {0x08, 0x01, 0x0C, 0x0D, 0x05, 0x04, 0x11, 0x0F}).size(), 0);
}
