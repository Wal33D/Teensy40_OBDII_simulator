// Service 01 (current data), SAE J1979.
#include "harness.h"

namespace {

// True when the engine ECU sends a positive answer (41 <pid> ...) to 01 <pid>.
bool engine_answers(uint8_t pid) {
    Exchange x = request(0x7DF, {0x01, pid});
    std::vector<uint8_t> reply = x.bytes(0x7E8);
    return reply.size() >= 3 && reply[0] == 0x41 && reply[1] == pid;
}

// PID and data bytes of the engine's answer to a one-PID request ("0C 09 7C").
std::vector<uint8_t> pid_and_data(uint8_t pid) {
    std::vector<uint8_t> reply = request(0x7DF, {0x01, pid}).bytes(0x7E8);
    if (reply.size() < 2) return {};
    return std::vector<uint8_t>(reply.begin() + 1, reply.end());
}

// What one message for several PIDs has to be: 41, then PID and data of each.
std::string batch_of(std::initializer_list<uint8_t> pids) {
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

}  // namespace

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

    // Leave the simulation in idle for the tests that follow.
    fake::random_offset = 0;
    advance(10001);
    CHECK_EQ(next_speed(), 0);
    CHECK_EQ(next_speed(), 0);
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
    Exchange x = request(0x7DF, {0x01, 0x0C, 0x05, 0x04});
    CHECK_EQ(x.replies.size(), 2);
    CHECK_EQ(x.payload(0x7E8), batch_of({0x0C, 0x05, 0x04}));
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

    // A length byte above 7 is not a valid single frame. It is not read as a
    // batch (no reading past the frame); the first PID is answered as before.
    std::vector<CAN_message_t> sent =
        send_raw(0x7DF, {0x08, 0x01, 0x0C, 0x0D, 0x05, 0x04, 0x11, 0x0F});
    CHECK_EQ(sent.size(), 1);
    CHECK_EQ(frame_text(sent.at(0)).substr(0, 12), "7E8 04 41 0C");
}
