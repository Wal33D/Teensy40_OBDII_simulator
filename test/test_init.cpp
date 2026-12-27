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
