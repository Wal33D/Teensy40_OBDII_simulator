// Services 07 (pending DTCs) and 0A (permanent DTCs) on CAN, SAE J1979. Both
// answer in the format of service 03: response id, number of DTCs, two bytes
// per DTC. A car without such codes answers "47 00" / "4A 00"; silence (NO
// DATA on the scanner) is not a valid answer for a 2018 US vehicle.
//
// Also here: what a request for a service nobody implements gets.
#include "harness.h"

namespace {

std::string engine(std::initializer_list<uint8_t> payload) {
    return request(0x7DF, payload).payload(0x7E8);
}

}  // namespace

TEST(mode_07_without_a_fault_reports_zero_pending_codes) {
    Exchange x = request(0x7DF, {0x07});
    CHECK_EQ(x.frames.size(), 1);
    CHECK_EQ(frame_text(x.frames.at(0)), "7E8 02 47 00 00 00 00 00 00");
}

TEST(mode_07_reports_the_codes_of_the_fault_until_they_are_cleared) {
    press_sw1();  // fault present: P0100 and P0200
    Exchange x = request(0x7DF, {0x07});
    CHECK_EQ(x.frames.size(), 1);
    CHECK_EQ(frame_text(x.frames.at(0)), "7E8 06 47 02 01 00 02 00 00");
    CHECK_EQ(engine({0x03}), "43 02 01 00 02 00");  // confirmed as well

    CHECK_EQ(engine({0x04}), "44");
    CHECK_EQ(engine({0x07}), "47 00");
}

TEST(mode_0A_without_a_fault_reports_zero_permanent_codes) {
    Exchange x = request(0x7DF, {0x0A});
    CHECK_EQ(x.frames.size(), 1);
    CHECK_EQ(frame_text(x.frames.at(0)), "7E8 02 4A 00 00 00 00 00 00");
}

TEST(mode_0A_permanent_codes_survive_mode_04) {
    press_sw1();
    CHECK_EQ(engine({0x0A}), "4A 02 01 00 02 00");

    // A scan tool cannot erase permanent codes: 04 clears the confirmed and
    // pending codes and the MIL, the permanent ones stay.
    CHECK_EQ(engine({0x04}), "44");
    CHECK_EQ(engine({0x03}), "43 00");
    CHECK_EQ(engine({0x07}), "47 00");
    CHECK_EQ(engine({0x01, 0x01}), "41 01 00 07 E5 E5");  // MIL off, no DTC counted
    CHECK_EQ(engine({0x0A}), "4A 02 01 00 02 00");
    CHECK_EQ(engine({0x04}), "44");                        // a second clear changes nothing
    CHECK_EQ(engine({0x0A}), "4A 02 01 00 02 00");
}

TEST(mode_0A_permanent_codes_go_when_the_fault_is_taken_away_with_sw1) {
    press_sw1();           // fault on
    request(0x7DF, {0x04});
    press_sw1();           // fault on again (04 left no DTC to switch off)
    CHECK_EQ(engine({0x03}), "43 02 01 00 02 00");
    press_sw1();           // fault off: the ECU itself drops the permanent codes
    CHECK_EQ(engine({0x03}), "43 00");
    CHECK_EQ(engine({0x07}), "47 00");
    CHECK_EQ(engine({0x0A}), "4A 00");
}

TEST(mode_0A_permanent_codes_are_gone_after_a_power_cycle) {
    press_sw1();
    request(0x7DF, {0x04});
    sim_reset();  // the simulator keeps nothing over a power cycle
    CHECK_EQ(engine({0x0A}), "4A 00");
}

// Functional request (7DF) for a service no ECU has: no answer at all.
// Physical request (7E0, 7E1, 7E3): the addressed ECU answers
// 7F <service> 11 (serviceNotSupported).
TEST(unsupported_service_is_silent_on_7DF_and_refused_on_a_physical_id) {
    CHECK_EQ(request(0x7DF, {0x08, 0x01}).frames.size(), 0);
    CHECK_EQ(request(0x7DF, {0x05, 0x00, 0x01}).frames.size(), 0);
    CHECK_EQ(request(0x7DF, {0x22, 0xF1, 0x90}).frames.size(), 0);

    Exchange x = request(0x7E0, {0x08, 0x01});
    CHECK_EQ(x.frames.size(), 1);
    CHECK_EQ(frame_text(x.frames.at(0)), "7E8 03 7F 08 11 00 00 00 00");

    x = request(0x7E1, {0x05, 0x00, 0x01});
    CHECK_EQ(x.frames.size(), 1);
    CHECK_EQ(x.payload(0x7E9), "7F 05 11");

    x = request(0x7E3, {0x22, 0xF1, 0x90});
    CHECK_EQ(x.frames.size(), 1);
    CHECK_EQ(x.payload(0x7EB), "7F 22 11");

    // Not a single frame with a service in it: nothing to refuse.
    CHECK_EQ(send_raw(0x7E0, {0x00, 0x08}).size(), 0);
    CHECK_EQ(send_raw(0x7E0, {0x21, 0x08}).size(), 0);
}
