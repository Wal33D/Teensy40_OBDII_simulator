// Service 02 (freeze frame) on CAN, SAE J1979:
//   request   02 <PID> <frame number>
//   response  42 <PID> <frame number> <data>
// One request holds up to three PID / frame number pairs, answered in one message.
// PID 02 is the DTC that caused the frame to be stored (00 00 when none is).
#include "harness.h"

namespace {

// The driving simulation in its highway state (random(0, 5) = 3: about
// 1,600 RPM, 79 km/h, values that differ from PID to PID), polled once.
void drive_on_the_highway() {
    fake::random_offset = 3;
    advance(10001);
    request(0x7DF, {0x01, 0x0C});
}

// One press of SW1 on the highway sets the DTCs and stores both frames.
void store_freeze_frames() {
    drive_on_the_highway();
    press_sw1();
}

std::string freeze(uint8_t pid, uint8_t frame = 0x00) {
    return request(0x7DF, {0x02, pid, frame}).payload(0x7E8);
}

std::string two_bytes(unsigned value) {
    return hex({(uint8_t)(value >> 8), (uint8_t)(value & 0xFF)});
}

std::string one_byte(unsigned value) {
    return hex({(uint8_t)value});
}

}  // namespace

TEST(mode_02_answers_carry_the_frame_number_after_the_pid) {
    store_freeze_frames();
    const freeze_frame_t& f = freeze_frame[0];
    CHECK(f.engine_rpm != 0 && f.maf_airflow != 0 && f.coolant_temp != 0);

    CHECK_EQ(freeze(0x0C), "42 0C 00 " + two_bytes(f.engine_rpm));
    CHECK_EQ(freeze(0x05), "42 05 00 " + one_byte(f.coolant_temp));
    CHECK_EQ(freeze(0x0D), "42 0D 00 " + one_byte(f.vehicle_speed));
    CHECK_EQ(freeze(0x10), "42 10 00 " + two_bytes(f.maf_airflow));
    CHECK_EQ(freeze(0x11), "42 11 00 " + one_byte(f.throttle_position));
    // PID 14: A = sensor voltage (one byte, 0.005 V per bit), B = FF (no trim
    // from this sensor), the layout of service 01 PID 14.
    CHECK_EQ(freeze(0x14), "42 14 00 " + hex({(uint8_t)f.o2_voltage, 0xFF}));
    std::vector<uint8_t> live = request(0x7DF, {0x01, 0x14}).bytes(0x7E8);
    CHECK_EQ(live.size(), 4);
    if (live.size() == 4) CHECK_EQ((int)live[3], 0xFF);

    // Second frame: its own number is echoed.
    CHECK_EQ(freeze(0x0C, 0x01), "42 0C 01 " + two_bytes(freeze_frame[1].engine_rpm));

    // The raw frame, with the ISO-TP length counting the frame number byte.
    Exchange x = request(0x7DF, {0x02, 0x0D, 0x00});
    CHECK_EQ(x.frames.size(), 1);
    CHECK_EQ((int)x.frames.at(0).buf[0], 0x04);
}

TEST(mode_02_request_without_frame_byte_means_frame_0) {
    store_freeze_frames();
    CHECK_EQ(request(0x7DF, {0x02, 0x0D}).payload(0x7E8),
             "42 0D 00 " + one_byte(freeze_frame[0].vehicle_speed));
}

TEST(mode_02_pid_02_returns_the_dtc_that_stored_the_frame) {
    store_freeze_frames();
    CHECK_EQ(freeze(0x02, 0x00), "42 02 00 01 00");  // P0100
    CHECK_EQ(freeze(0x02, 0x01), "42 02 01 02 00");  // P0200
}

TEST(mode_02_supported_pid_bitmap_matches_what_is_answered) {
    store_freeze_frames();
    // 02, 05, 0C, 0D, 10, 11, 14
    CHECK_EQ(freeze(0x00), "42 00 00 48 19 90 00");

    std::vector<uint8_t> bitmap = request(0x7DF, {0x02, 0x00, 0x00}).bytes(0x7E8);
    CHECK_EQ(bitmap.size(), 7);
    if (bitmap.size() != 7) return;
    for (int pid = 0x01; pid <= 0x20; pid++) {
        bool claimed = bitmap[3 + (pid - 1) / 8] & (0x80 >> ((pid - 1) % 8));
        Exchange x = request(0x7DF, {0x02, (uint8_t)pid, 0x00});
        bool answered = x.count(0x7E8) == 1 && x.bytes(0x7E8).size() > 3 &&
                        x.bytes(0x7E8)[0] == 0x42 && x.bytes(0x7E8)[1] == pid;
        if (claimed != answered) {
            test_fail(__FILE__, __LINE__, "freeze frame PID " + hex({(uint8_t)pid}) +
                      (claimed ? " is in the bitmap but not answered"
                               : " is answered but not in the bitmap"));
        }
    }
}

TEST(mode_02_unsupported_pid_or_frame_gets_no_reply) {
    store_freeze_frames();
    CHECK_EQ(request(0x7DF, {0x02, 0x01, 0x00}).frames.size(), 0);  // PID not in frames
    CHECK_EQ(request(0x7DF, {0x02, 0x0C, 0x02}).frames.size(), 0);  // frame 2 does not exist
    CHECK_EQ(request(0x7DF, {0x02, 0x02, 0x02}).frames.size(), 0);
}

TEST(mode_02_without_stored_frame_answers_only_pid_00_and_02) {
    CHECK_EQ(freeze(0x00), "42 00 00 48 19 90 00");
    CHECK_EQ(freeze(0x02), "42 02 00 00 00");  // DTC 0000: no freeze frame stored
    CHECK_EQ(request(0x7DF, {0x02, 0x0C, 0x00}).frames.size(), 0);
    CHECK_EQ(request(0x7DF, {0x02, 0x05, 0x00}).frames.size(), 0);
}

// The frame is what the scanner was showing: the service 01 values at the
// moment of the SW1 press. It stays that way while the live values go on.
TEST(mode_02_frames_hold_the_live_values_of_the_moment_sw1_was_pressed) {
    drive_on_the_highway();
    // 41, then PID and data of 05 0C 0D 10 11 14 in one answer.
    std::vector<uint8_t> live = request(0x7DF, {0x01, 0x05, 0x0C, 0x0D, 0x10, 0x11, 0x14}).bytes(0x7E8);
    CHECK_EQ(live.size(), 1 + 2 + 3 + 2 + 3 + 2 + 3);
    if (live.size() != 16) return;
    CHECK_EQ((int)live[7], 79);  // 0D: the highway state, not a value at rest
    press_sw1();

    fake::random_offset = 0;  // idle
    advance(10001);
    CHECK_EQ(request(0x7DF, {0x01, 0x0D}).payload(0x7E8), "41 0D 00");

    for (uint8_t frame : {0x00, 0x01}) {
        size_t at = 1;
        for (size_t data_len : {1, 2, 1, 2, 1, 2}) {
            uint8_t pid = live[at];
            std::vector<uint8_t> expected = {0x42, pid, frame};
            expected.insert(expected.end(), live.begin() + at + 1, live.begin() + at + 1 + data_len);
            CHECK_EQ(freeze(pid, frame), hex(expected));
            at += 1 + data_len;
        }
    }
}

TEST(mode_02_frame_stored_before_the_first_poll_is_a_warm_idle) {
    press_sw1();
    CHECK_EQ(freeze(0x0C), "42 0C 00 09 90");  // 612 RPM
    CHECK_EQ(freeze(0x05), "42 05 00 87");     // 95 C
    CHECK_EQ(freeze(0x0D), "42 0D 00 00");     // 0 km/h
    CHECK_EQ(freeze(0x10), "42 10 00 00 99");  // 1.53 g/s
}

TEST(mode_02_second_sw1_press_removes_the_frames_with_the_dtcs) {
    store_freeze_frames();
    press_sw1();  // DTCs off again
    CHECK_EQ(request(0x7DF, {0x03}).payload(0x7E8), "43 00");
    for (uint8_t frame : {0x00, 0x01}) {
        CHECK_EQ(freeze(0x02, frame), "42 02 " + one_byte(frame) + " 00 00");
        CHECK_EQ(request(0x7DF, {0x02, 0x0C, frame}).frames.size(), 0);
    }
}

TEST(mode_02_mode_04_clears_the_frames) {
    store_freeze_frames();
    request(0x7DF, {0x04});
    for (uint8_t frame : {0x00, 0x01}) {
        CHECK_EQ(freeze(0x02, frame), "42 02 " + one_byte(frame) + " 00 00");
        CHECK_EQ(request(0x7DF, {0x02, 0x0C, frame}).frames.size(), 0);
    }
}

// The answer to one pair without the leading 42.
static std::string part(uint8_t pid, uint8_t frame = 0x00) {
    return freeze(pid, frame).substr(3);
}

TEST(mode_02_two_or_three_pairs_are_answered_in_one_message) {
    store_freeze_frames();

    // 42 0D 00 ss 05 00 tt: seven bytes, a single frame.
    Exchange x = request(0x7DF, {0x02, 0x0D, 0x00, 0x05, 0x00});
    CHECK_EQ(x.frames.size(), 1);
    CHECK_EQ(x.payload(0x7E8), "42 " + part(0x0D) + " " + part(0x05));

    // Eight bytes and more: one multi-frame message, in the order of the request.
    x = request(0x7DF, {0x02, 0x0C, 0x00, 0x0D, 0x00});
    CHECK_EQ(x.replies.size(), 1);
    CHECK_EQ(x.payload(0x7E8), "42 " + part(0x0C) + " " + part(0x0D));
    x = request(0x7E0, {0x02, 0x10, 0x00, 0x0C, 0x00, 0x14, 0x00});
    CHECK_EQ(x.replies.size(), 1);
    CHECK_EQ(x.payload(0x7E8), "42 " + part(0x10) + " " + part(0x0C) + " " + part(0x14));

    // The longest answer: 1 + 3 x 6 bytes.
    x = request(0x7DF, {0x02, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00});
    CHECK_EQ(x.payload(0x7E8), "42 00 00 48 19 90 00 00 01 48 19 90 00 00 00 48 19 90 00");

    // Each pair has its own frame number.
    x = request(0x7DF, {0x02, 0x02, 0x00, 0x02, 0x01});
    CHECK_EQ(x.payload(0x7E8), "42 02 00 01 00 02 01 02 00");  // P0100, P0200
}

TEST(mode_02_pairs_without_an_answer_are_left_out) {
    // No frame stored: only the DTC (00 00) is there.
    CHECK_EQ(request(0x7DF, {0x02, 0x0C, 0x00, 0x02, 0x00}).payload(0x7E8), "42 02 00 00 00");
    CHECK_EQ(request(0x7DF, {0x02, 0x0C, 0x00, 0x05, 0x00}).frames.size(), 0);

    store_freeze_frames();
    // PID 01 is not in the frames, frame 2 does not exist.
    CHECK_EQ(request(0x7DF, {0x02, 0x01, 0x00, 0x05, 0x00, 0x0D, 0x02}).payload(0x7E8),
             "42 " + part(0x05));
    CHECK_EQ(request(0x7DF, {0x02, 0x01, 0x00, 0x0C, 0x02}).frames.size(), 0);
}
