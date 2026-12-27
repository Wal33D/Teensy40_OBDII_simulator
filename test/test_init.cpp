// What ecu_sim.init() itself starts again. The tests call it alone: sim_reset()
// would also empty the bus and set the pins to 0.
#include "harness.h"

TEST(init_puts_the_red_led_out_with_the_fault) {
    press_sw1();
    CHECK_EQ((int)fake::pin_level[LED_red], HIGH);

    ecu_sim.init(500000);
    CHECK_EQ(request(0x7DF, {0x01, 0x01}).payload(0x7E8), "41 01 00 07 E5 00");  // MIL off, no codes
    CHECK_EQ((int)fake::pin_level[LED_red], LOW);

    press_sw1();  // one press sets the fault again
    CHECK_EQ((int)fake::pin_level[LED_red], HIGH);
}

TEST(init_ends_running_multi_frame_answers) {
    send_raw(0x7DF, {0x02, 0x09, 0x04});  // three first frames, waiting for flow control
    ecu_sim.init(500000);
    size_t sent = fake::bus.from_ecu.size();
    for (uint32_t id : {0x7E0, 0x7E1, 0x7E3}) send_raw(id, {0x30, 0x00, 0x00});
    advance(10);
    CHECK_EQ(fake::bus.from_ecu.size() - sent, 0);

    send_raw(0x7E0, {0x02, 0x09, 0x08});
    send_raw(0x7E0, {0x30, 0x00, 0x14});  // consecutive frames going out, 21 ms apart
    advance(30);
    ecu_sim.init(500000);
    sent = fake::bus.from_ecu.size();
    advance(200);
    CHECK_EQ(fake::bus.from_ecu.size() - sent, 0);
}

TEST(init_drops_a_waiting_answer) {
    CHECK_EQ(send_raw(0x7DF, {0x02, 0x01, 0x00}).size(), 1);  // 7E8; 7E9 follows 5 ms later
    ecu_sim.init(500000);
    advance(20);
    CHECK_EQ(fake::bus.from_ecu.size(), 1);
}

TEST(init_removes_both_freeze_frames) {
    press_sw1();
    for (uint8_t frame : {0x00, 0x01})
        CHECK_EQ(request(0x7DF, {0x02, 0x0C, frame}).frames.size(), 1);

    ecu_sim.init(500000);
    for (uint8_t frame : {0x00, 0x01})
        CHECK_EQ(request(0x7DF, {0x02, 0x0C, frame}).frames.size(), 0);
}

// Load (04), throttle (11) and O2 voltage (14) are those of a warm engine at idle again.
TEST(init_sets_load_throttle_and_o2_voltage) {
    fake::random_offset = 3;  // highway
    advance(10001);
    CHECK_EQ(request(0x7E0, {0x01, 0x04, 0x11, 0x14}).payload(0x7E8), "41 04 5E 11 4A 14 49 FF");

    ecu_sim.init(500000);
    CHECK_EQ(request(0x7E0, {0x01, 0x04, 0x11, 0x14}).payload(0x7E8), "41 04 3E 11 1E 14 5A FF");
}
