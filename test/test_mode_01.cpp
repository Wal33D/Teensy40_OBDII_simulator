// Service 01 (current data), SAE J1979.
#include "harness.h"

namespace {

// True when the engine ECU sends a positive answer (41 <pid> ...) to 01 <pid>.
bool engine_answers(uint8_t pid) {
    Exchange x = request(0x7DF, {0x01, pid});
    std::vector<uint8_t> reply = x.bytes(0x7E8);
    return reply.size() >= 3 && reply[0] == 0x41 && reply[1] == pid;
}

}  // namespace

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

// On CAN an ECU does not answer a PID it does not support: no negative
// response, the scanner times out and shows NO DATA.
TEST(mode_01_unsupported_pid_gets_no_reply) {
    CHECK_EQ(request(0x7DF, {0x01, 0x02}).frames.size(), 0);
    CHECK_EQ(request(0x7DF, {0x01, 0x78}).frames.size(), 0);
    CHECK_EQ(request(0x7DF, {0x01, 0x60}).frames.size(), 0);  // next bitmap after 01 40
    CHECK_EQ(request(0x7E0, {0x01, 0x02}).frames.size(), 0);  // same on the engine's own id
}
