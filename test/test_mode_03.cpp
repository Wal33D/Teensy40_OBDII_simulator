// Service 03 (stored DTCs) on CAN: 43, number of DTCs, then two bytes per DTC.
// The MIL state is not part of this message; it is bit 7 of service 01 PID 01 byte A.
#include "harness.h"

TEST(mode_03_count_byte_is_the_plain_number_of_dtcs) {
    press_sw1();  // sets P0100 and P0200

    Exchange x = request(0x7DF, {0x03});
    CHECK_EQ(x.frames.size(), 1);
    CHECK_EQ(frame_text(x.frames.at(0)), "7E8 06 43 02 01 00 02 00 00");

    // What a scanner checks: the count matches the DTC bytes that follow.
    std::vector<uint8_t> reply = x.bytes(0x7E8);
    CHECK_EQ(reply.size(), 6);
    CHECK_EQ((int)reply.at(1) * 2, (int)reply.size() - 2);
}

TEST(mode_01_pid_01_still_carries_the_mil_bit_and_count) {
    press_sw1();
    std::vector<uint8_t> reply = request(0x7DF, {0x01, 0x01}).bytes(0x7E8);
    CHECK_EQ(reply.size(), 6);
    CHECK_EQ((int)reply.at(2), 0x82);  // MIL on (bit 7) + 2 DTCs
}
