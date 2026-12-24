// Addressing on CAN (ISO 15765-4):
//   7DF  functional request: every ECU that supports it answers
//   7E0  physical request to the engine ECU        -> only 7E8 answers
//   7E1  physical request to the transmission ECU  -> only 7E9 answers
//   7E3  physical request to the fuel pump ECU     -> only 7EB answers
// An ECU asked on its own id for a service it does not have answers
// 7F <service> 11; for a PID it does not have it stays silent, as on 7DF.
#include "harness.h"

namespace {

// "7E9: 41 00 18 00 00 00" for every reply, in order; "" when nobody answered.
std::string who_answers(uint32_t id, std::initializer_list<uint8_t> payload) {
    Exchange x = request(id, payload);
    std::string text;
    for (const Reply& reply : x.replies) {
        if (!text.empty()) text += " | ";
        char from[8];
        snprintf(from, sizeof(from), "%03X: ", (unsigned)reply.id);
        text += from + (reply.error.empty() ? hex(reply.data) : "(error: " + reply.error + ")");
    }
    return text;
}

}  // namespace

TEST(physical_mode_01_request_is_answered_only_by_the_addressed_ecu) {
    // PID 00: on 7DF both ECUs, on a physical id only its own ECU.
    CHECK_EQ(who_answers(0x7DF, {0x01, 0x00}),
             "7E8: 41 00 BF BF B8 93 | 7E9: 41 00 18 00 00 00");
    CHECK_EQ(who_answers(0x7E0, {0x01, 0x00}), "7E8: 41 00 BF BF B8 93");
    CHECK_EQ(who_answers(0x7E1, {0x01, 0x00}), "7E9: 41 00 18 00 00 00");

    // A PID both have.
    CHECK_EQ(who_answers(0x7E0, {0x01, 0x05}), "7E8: 41 05 87");
    CHECK_EQ(who_answers(0x7E1, {0x01, 0x05}), "7E9: 41 05 87");

    // RPM is an engine PID: the transmission ECU does not have it and the
    // engine ECU was not asked.
    CHECK_EQ(who_answers(0x7E1, {0x01, 0x0C}), "");
    CHECK_EQ(request(0x7E0, {0x01, 0x0C}).count(0x7E8), 1);

    // Several PIDs in one request.
    CHECK_EQ(who_answers(0x7E1, {0x01, 0x0C, 0x05}), "7E9: 41 05 87");
    Exchange x = request(0x7E0, {0x01, 0x0D, 0x05});
    CHECK_EQ(x.replies.size(), 1);
    CHECK_EQ(x.count(0x7E8), 1);
}

TEST(physical_mode_09_request_is_answered_only_by_the_addressed_ecu) {
    CHECK_EQ(request(0x7DF, {0x09, 0x06}).replies.size(), 3);
    CHECK_EQ(who_answers(0x7E0, {0x09, 0x06}), "7E8: 49 06 01 EB 85 49 39");
    CHECK_EQ(who_answers(0x7E1, {0x09, 0x06}), "7E9: 49 06 01 5D EF 71 AD");
    CHECK_EQ(who_answers(0x7E3, {0x09, 0x06}), "7EB: 49 06 01 8C D7 FF 6C");

    CHECK_EQ(who_answers(0x7E0, {0x09, 0x00}), "7E8: 49 00 55 40 10 00");
    CHECK_EQ(who_answers(0x7E1, {0x09, 0x00}), "7E9: 49 00 54 40 00 00");
    CHECK_EQ(who_answers(0x7E3, {0x09, 0x00}), "7EB: 49 00 54 40 00 00");

    // InfoTypes 08 and 14 belong to the engine ECU alone.
    CHECK_EQ(who_answers(0x7E1, {0x09, 0x08}), "");
    CHECK_EQ(who_answers(0x7E3, {0x09, 0x08}), "");
    CHECK_EQ(who_answers(0x7E1, {0x09, 0x14}), "");
    CHECK_EQ(request(0x7E0, {0x09, 0x08}).bytes(0x7E8).size(), 43);
    CHECK_EQ(who_answers(0x7E0, {0x09, 0x14}), "7E8: 49 14 01 00 18");

    // Calibration id and ECU name: one multi-frame answer from the ECU asked.
    Exchange x = request(0x7E1, {0x09, 0x04});
    CHECK_EQ(x.replies.size(), 1);
    CHECK_EQ(x.bytes(0x7E9).size(), 19);
    x = request(0x7E0, {0x09, 0x0A});
    CHECK_EQ(x.replies.size(), 1);
    CHECK_EQ(x.bytes(0x7E8).size(), 23);
}

TEST(physical_request_for_a_service_of_another_ecu_is_refused) {
    press_sw1();  // DTCs and freeze frames in the engine ECU

    // The transmission ECU has services 01 and 09 only.
    CHECK_EQ(who_answers(0x7E1, {0x03}), "7E9: 7F 03 11");
    CHECK_EQ(who_answers(0x7E1, {0x07}), "7E9: 7F 07 11");
    CHECK_EQ(who_answers(0x7E1, {0x0A}), "7E9: 7F 0A 11");
    CHECK_EQ(who_answers(0x7E1, {0x02, 0x0C, 0x00}), "7E9: 7F 02 11");
    CHECK_EQ(who_answers(0x7E1, {0x06, 0x00}), "7E9: 7F 06 11");

    // A clear sent to the transmission ECU must not clear the engine's codes.
    CHECK_EQ(who_answers(0x7E1, {0x04}), "7E9: 7F 04 11");
    CHECK_EQ((int)ecu.dtc, 1);
    CHECK_EQ(who_answers(0x7DF, {0x03}), "7E8: 43 02 01 00 02 00");
    CHECK_EQ(who_answers(0x7DF, {0x01, 0x01}), "7E8: 41 01 82 07 E5 00");

    // The fuel pump ECU has service 09 only.
    CHECK_EQ(who_answers(0x7E3, {0x01, 0x00}), "7EB: 7F 01 11");
    CHECK_EQ(who_answers(0x7E3, {0x04}), "7EB: 7F 04 11");
    CHECK_EQ((int)ecu.dtc, 1);

    // The engine ECU has them all.
    CHECK_EQ(who_answers(0x7E0, {0x03}), "7E8: 43 02 01 00 02 00");
    CHECK_EQ(who_answers(0x7E0, {0x02, 0x02, 0x00}), "7E8: 42 02 00 01 00");
    CHECK_EQ(who_answers(0x7E0, {0x06, 0x00}), "7E8: 46 00 80 00 00 01");
    CHECK_EQ(who_answers(0x7E0, {0x04}), "7E8: 44");
    CHECK_EQ((int)ecu.dtc, 0);
}
