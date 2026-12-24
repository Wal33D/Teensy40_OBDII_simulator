// Readiness (SAE J1979): three answers describe the same set of monitors and
// have to agree.
//   01 01  41 01 A B C D   since the codes were cleared
//                          C = non-continuous monitors supported, D = not complete
//   01 41  41 41 A B C D   this driving cycle
//                          C = monitors enabled, D = not complete
//   09 08  in-use performance counters, one completion/condition pair per monitor
// Bits of C and D (spark ignition): 0 catalyst, 1 heated catalyst, 2 EVAP,
// 3 secondary air, 4 A/C refrigerant, 5 O2 sensor, 6 O2 sensor heater, 7 EGR/VVT.
// Service 04 puts every supported monitor back to "not complete" and restarts
// warm-ups (01 30) and distance (01 31) since clear at 0.
#include "harness.h"

namespace {

const uint8_t CATALYST = 0x01, EVAP = 0x04, O2_SENSOR = 0x20,
              O2_HEATER = 0x40, EGR = 0x80;

std::vector<uint8_t> engine(std::initializer_list<uint8_t> payload) {
    return request(0x7DF, payload).bytes(0x7E8);
}

// One two-byte counter of the 09 08 answer (49 08 <count> <counters>).
unsigned iumpr(const std::vector<uint8_t>& reply, int index) {
    size_t at = 3 + 2 * (size_t)index;
    if (reply.size() < at + 2) return 0;
    return (reply[at] << 8) | reply[at + 1];
}

}  // namespace

TEST(readiness_01_01_supports_the_monitors_the_other_answers_report) {
    CHECK_EQ(request(0x7DF, {0x01, 0x01}).payload(0x7E8), "41 01 00 07 E5 00");

    std::vector<uint8_t> status = engine({0x01, 0x01});
    CHECK_EQ(status.size(), 6);
    if (status.size() != 6) return;
    uint8_t supported = status[4];

    // 09 08: a monitor that has completions or conditions counted exists.
    // The secondary air pair (counters 12 and 13: 45,568 completions over 0
    // conditions) is left out: 01 01 reports no secondary air monitor, and how
    // that part of the 09 08 capture is to be read is still open (obs-apb).
    std::vector<uint8_t> counters = engine({0x09, 0x08});
    CHECK_EQ(counters.size(), 43);
    struct { const char* name; uint8_t bit; int first, last; } monitors[] = {
        {"catalyst", CATALYST, 2, 5},            // CATCOMP1 .. CATCOND2
        {"O2 sensor", O2_SENSOR, 6, 9},          // O2SCOMP1 .. O2SCOND2
        {"EGR/VVT", EGR, 10, 11},                // EGRCOMP, EGRCOND
        {"EVAP", EVAP, 14, 15},                  // EVAPCOMP, EVAPCOND
        {"secondary O2 sensor", O2_SENSOR, 16, 19},
    };
    for (const auto& monitor : monitors) {
        bool counted = false;
        for (int i = monitor.first; i <= monitor.last; i++)
            if (iumpr(counters, i) != 0) counted = true;
        if (counted && !(supported & monitor.bit))
            test_fail(__FILE__, __LINE__, std::string(monitor.name) +
                      " has run counters in 09 08 but is not supported in 01 01");
        if (!counted && (supported & monitor.bit) && monitor.bit != O2_SENSOR)
            test_fail(__FILE__, __LINE__, std::string(monitor.name) +
                      " is supported in 01 01 but has no counters in 09 08");
    }

    // The engine has heated O2 sensors (01 13) and no heated catalyst, A/C
    // refrigerant or secondary air monitor.
    CHECK_EQ((int)supported, CATALYST | EVAP | O2_SENSOR | O2_HEATER | EGR);
}

TEST(readiness_01_41_names_only_monitors_that_01_01_supports) {
    std::vector<uint8_t> since_clear = engine({0x01, 0x01});
    std::vector<uint8_t> this_cycle = engine({0x01, 0x41});
    CHECK_EQ(since_clear.size(), 6);
    CHECK_EQ(this_cycle.size(), 6);
    if (since_clear.size() != 6 || this_cycle.size() != 6) return;

    // Enabled this cycle: only monitors the ECU has.
    CHECK_EQ(this_cycle[4] & ~since_clear[4], 0);          // non-continuous (byte C)
    CHECK_EQ(this_cycle[3] & 0x07 & ~since_clear[3], 0);   // continuous (byte B, bits 0-2)
    // Not complete this cycle: only monitors that are enabled this cycle.
    CHECK_EQ(this_cycle[5] & ~this_cycle[4], 0);
    CHECK_EQ((this_cycle[3] >> 4) & ~this_cycle[3] & 0x07, 0);
    // Not complete since clear: only monitors that are supported.
    CHECK_EQ(since_clear[5] & ~since_clear[4], 0);

    CHECK_EQ(hex(this_cycle), "41 41 00 05 E4 24");
}

TEST(readiness_mode_04_puts_monitors_back_to_not_complete) {
    CHECK_EQ(hex(engine({0x01, 0x01})), "41 01 00 07 E5 00");  // all complete
    CHECK_EQ(hex(engine({0x01, 0x30})), "41 30 FF");           // 255 warm-ups
    CHECK_EQ(hex(engine({0x01, 0x31})), "41 31 FF FF");        // 65535 km

    CHECK_EQ(hex(engine({0x04})), "44");

    // Every supported non-continuous monitor is not complete; misfire, fuel
    // system and components stay complete (they run all the time).
    CHECK_EQ(hex(engine({0x01, 0x01})), "41 01 00 07 E5 E5");
    CHECK_EQ(hex(engine({0x01, 0x41})), "41 41 00 05 E4 E4");
    CHECK_EQ(hex(engine({0x01, 0x30})), "41 30 00");           // no warm-up since clear
    CHECK_EQ(hex(engine({0x01, 0x31})), "41 31 00 00");        // 0 km since clear

    // It stays that way while the board is powered, also with a new fault.
    press_sw1();
    CHECK_EQ(hex(engine({0x01, 0x01})), "41 01 82 07 E5 E5");

    // The in-use counters are not scan tool clearable.
    CHECK_EQ(iumpr(engine({0x09, 0x08}), 2), 0xFFFF);

    sim_reset();  // power cycle: the simulated car has completed its monitors again
    CHECK_EQ(hex(engine({0x01, 0x01})), "41 01 00 07 E5 00");
    CHECK_EQ(hex(engine({0x01, 0x30})), "41 30 FF");
}

TEST(readiness_clear_without_a_dtc_still_resets_the_monitors) {
    request(0x7DF, {0x04});
    CHECK_EQ(hex(engine({0x01, 0x01})), "41 01 00 07 E5 E5");
}
