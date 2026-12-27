// The two LEDs: red (MIL) is on while the fault is set, green flashes with every request.
#include "harness.h"

extern uint16_t flash_led_tick;  // The sketch's; harness.cpp has it on the host

TEST(led_red_follows_the_fault_set_with_sw1) {
    press_sw1();
    CHECK_EQ((int)fake::pin_level[LED_red], HIGH);
    press_sw1();
    CHECK_EQ((int)fake::pin_level[LED_red], LOW);
}

// The sketch counts flash_led_tick up every ms and puts the LED out after 50.
TEST(led_green_goes_on_with_a_request_and_its_time_starts_again) {
    for (uint32_t id : {0x7DF, 0x7E0, 0x7E1, 0x7E3}) {
        fake::pin_level[LED_green] = LOW;
        flash_led_tick = 40;
        send_raw(id, {0x02, 0x01, 0x05});
        CHECK_EQ((int)fake::pin_level[LED_green], HIGH);
        CHECK_EQ(flash_led_tick, 0);
    }
}
