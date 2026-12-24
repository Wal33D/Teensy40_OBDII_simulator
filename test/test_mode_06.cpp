// Service 06 (on-board monitoring test results) on CAN, SAE J1979:
//   request   06 <MID>
//   response  46 <MID> <4 byte bitmap>                      MID 00, 20, 40 ...: supported MIDs
//             46 { <MID> <TID> <unit/scaling id> <value> <min> <max> } ...   one group per test,
//                                                            value, min and max two bytes each
// Only the engine ECU has monitors, so only 7E8 answers.
#include "harness.h"

namespace {

std::vector<uint8_t> engine(std::initializer_list<uint8_t> payload) {
    return request(0x7DF, payload).bytes(0x7E8);
}

bool is_bitmap_mid(int mid) { return mid % 0x20 == 0; }

}  // namespace

TEST(mode_06_supported_mid_bitmaps_match_what_is_answered) {
    Exchange first = request(0x7DF, {0x06, 0x00});
    CHECK_EQ(first.frames.size(), 1);
    CHECK_EQ(frame_text(first.frames.at(0)), "7E8 06 46 00 80 00 00 01 00");

    int data_mids = 0;
    bool range_supported = true;  // 06 00 always is
    for (int base = 0x00; base <= 0xE0; base += 0x20) {
        std::vector<uint8_t> bitmap = engine({0x06, (uint8_t)base});
        if (!range_supported) {
            // A range the previous bitmap did not announce is not answered.
            CHECK_EQ(bitmap.size(), 0);
            continue;
        }
        CHECK_EQ(bitmap.size(), 6);
        if (bitmap.size() != 6) return;
        CHECK_EQ((int)bitmap[0], 0x46);
        CHECK_EQ((int)bitmap[1], base);

        for (int offset = 1; offset <= 0x20; offset++) {
            int mid = base + offset;
            if (mid > 0xFF) break;
            bool claimed = bitmap[2 + (offset - 1) / 8] & (0x80 >> ((offset - 1) % 8));
            if (is_bitmap_mid(mid)) {
                range_supported = claimed;
                continue;
            }
            std::vector<uint8_t> reply = engine({0x06, (uint8_t)mid});
            bool answered = !reply.empty();
            if (claimed != answered)
                test_fail(__FILE__, __LINE__, "MID " + hex({(uint8_t)mid}) +
                          (claimed ? " is in the bitmap but not answered"
                                   : " is answered but not in the bitmap"));
            if (!answered) continue;
            data_mids++;

            // 46, then groups of nine bytes that each start with the MID.
            CHECK_EQ((int)reply[0], 0x46);
            CHECK_EQ((reply.size() - 1) % 9, 0);
            for (size_t at = 1; at + 9 <= reply.size(); at += 9) {
                CHECK_EQ((int)reply[at], mid);
                unsigned value = (reply[at + 3] << 8) | reply[at + 4];
                unsigned low = (reply[at + 5] << 8) | reply[at + 6];
                unsigned high = (reply[at + 7] << 8) | reply[at + 8];
                CHECK(low <= value && value <= high);  // every simulated test passes
            }
        }
    }
    CHECK(data_mids >= 5);
}

TEST(mode_06_oxygen_sensor_results_are_a_multi_frame_message) {
    Exchange x = request(0x7DF, {0x06, 0x01});
    CHECK_EQ(x.replies.size(), 1);
    // MID 01 (O2 sensor bank 1 sensor 1):
    //   TID 01 rich to lean threshold, unit 0A (0.122 mV/bit): 0BB0 = 0.365 V, a constant
    //   TID 05 rich to lean switch time, unit 10 (1 ms/bit): 72 ms, limit 0..100 ms
    CHECK_EQ(x.payload(0x7E8),
             "46 01 01 0A 0B B0 0B B0 0B B0 01 05 10 00 48 00 00 00 64");
    CHECK_EQ(frame_text(x.frames.at(0)), "7E8 10 13 46 01 01 0A 0B B0");
}

TEST(mode_06_has_results_for_the_monitors_01_01_reports) {
    // 01 01 byte C = E5: catalyst, EVAP, O2 sensor, O2 sensor heater, EGR.
    for (uint8_t mid : {0x01, 0x21, 0x31, 0x3C, 0x41}) {
        std::vector<uint8_t> reply = engine({0x06, mid});
        CHECK(reply.size() >= 10);
        if (reply.size() >= 2) CHECK_EQ((int)reply[1], (int)mid);
    }
    // Misfire (01 01 byte B bit 0): counts, unit 24.
    CHECK_EQ(hex(engine({0x06, 0xA1})),
             "46 A1 0B 24 00 00 00 00 FF FF A1 0C 24 00 00 00 00 FF FF");
}

TEST(mode_06_several_bitmaps_in_one_request) {
    Exchange x = request(0x7DF, {0x06, 0x00, 0x20, 0x40});
    CHECK_EQ(x.replies.size(), 1);
    CHECK_EQ(x.payload(0x7E8), "46 00 80 00 00 01 20 80 00 80 11 40 80 00 00 01");

    // Test results are asked for one MID at a time: such a request is not answered.
    CHECK_EQ(request(0x7DF, {0x06, 0x01, 0x21}).frames.size(), 0);
    CHECK_EQ(request(0x7DF, {0x06, 0x00, 0x01}).frames.size(), 0);
}

TEST(mode_06_unsupported_mid_gets_no_reply) {
    CHECK_EQ(request(0x7DF, {0x06, 0x02}).frames.size(), 0);
    CHECK_EQ(request(0x7DF, {0x06, 0xC0}).frames.size(), 0);  // range not announced by 06 A0
    CHECK_EQ(request(0x7DF, {0x06}).frames.size(), 0);        // no MID in the request
}

TEST(mode_06_results_are_zero_after_mode_04_until_power_cycle) {
    request(0x7DF, {0x04});
    // No monitor has run since the clear: value and both limits are 0.
    CHECK_EQ(hex(engine({0x06, 0x21})), "46 21 80 20 00 00 00 00 00 00");
    CHECK_EQ(hex(engine({0x06, 0x01})),
             "46 01 01 0A 00 00 00 00 00 00 01 05 10 00 00 00 00 00 00");
    CHECK_EQ(hex(engine({0x06, 0x00})), "46 00 80 00 00 01");  // still the same monitors

    sim_reset();
    CHECK_EQ(hex(engine({0x06, 0x21})), "46 21 80 20 00 30 00 00 00 80");
}
