// Behaviour that is right today and has to stay right. These tests also show
// how the harness is used: request() is a scanner that follows ISO 15765-2,
// send_raw() puts one frame on the bus and returns the raw frames sent back.
#include "harness.h"

TEST(mode_03_without_dtc_reports_zero) {
    Exchange x = request(0x7DF, {0x03});
    CHECK_EQ(x.frames.size(), 1);
    CHECK_EQ(frame_text(x.frames.at(0)), "7E8 02 43 00 00 00 00 00 00");
    CHECK_EQ(x.payload(0x7E8), "43 00");
}

TEST(mode_04_clears_dtc_and_mil_lamp) {
    press_sw1();
    CHECK_EQ((int)ecu.dtc, 1);
    CHECK_EQ((int)fake::pin_level[LED_red], HIGH);

    Exchange x = request(0x7DF, {0x04});
    CHECK_EQ(x.payload(0x7E8), "44");
    CHECK_EQ((int)ecu.dtc, 0);
    CHECK_EQ((int)fake::pin_level[LED_red], LOW);
    CHECK_EQ(request(0x7DF, {0x03}).payload(0x7E8), "43 00");
}

TEST(mode_01_rpm_is_one_single_frame_from_the_engine) {
    Exchange x = request(0x7DF, {0x01, 0x0C});
    CHECK_EQ(x.frames.size(), 1);
    std::vector<uint8_t> reply = x.bytes(0x7E8);
    CHECK_EQ(reply.size(), 4);
    reply.resize(2);
    CHECK_EQ(hex(reply), "41 0C");
}

// 01 00 comes from both ECUs. 01 20 comes from the engine alone: the
// transmission's 01 00 bitmap does not announce PID 20.
TEST(mode_01_supported_pids_answered_by_the_ecus_that_announce_them) {
    Exchange first = request(0x7DF, {0x01, 0x00});
    CHECK_EQ(first.replies.size(), 2);
    CHECK_EQ(first.payload(0x7E8), "41 00 BF BF B8 93");
    CHECK_EQ(first.payload(0x7E9), "41 00 18 00 00 00");

    Exchange next = request(0x7DF, {0x01, 0x20});
    CHECK_EQ(next.replies.size(), 1);
    CHECK_EQ(next.payload(0x7E8), "41 20 A0 07 F1 19");
}

TEST(mode_09_supported_infotypes_from_three_ecus) {
    Exchange x = request(0x7DF, {0x09, 0x00});
    CHECK_EQ(x.replies.size(), 3);
    CHECK_EQ(x.payload(0x7E8), "49 00 55 40 10 00");
    CHECK_EQ(x.payload(0x7E9), "49 00 54 40 00 00");
    CHECK_EQ(x.payload(0x7EB), "49 00 54 40 00 00");
}

// The VIN text itself is deliberately not checked here: only the framing.
TEST(mode_09_vin_is_a_20_byte_multi_frame_reply) {
    Exchange x = request(0x7DF, {0x09, 0x02});
    CHECK_EQ(x.frames.size(), 3);
    CHECK_EQ(frame_text(x.frames.at(0)).substr(0, 18), "7E8 10 14 49 02 01");
    CHECK_EQ((int)x.frames.at(1).buf[0], 0x21);
    CHECK_EQ((int)x.frames.at(2).buf[0], 0x22);

    std::vector<uint8_t> vin = x.bytes(0x7E8);
    CHECK_EQ(vin.size(), 20);
    for (size_t i = 3; i < vin.size(); i++) CHECK(vin[i] >= '0' && vin[i] <= 'Z');
}

TEST(multi_frame_reply_waits_for_flow_control) {
    std::vector<CAN_message_t> sent = send_raw(0x7DF, {0x02, 0x09, 0x02});
    CHECK_EQ(sent.size(), 1);
    CHECK_EQ((int)sent.at(0).buf[0], 0x10);

    advance(500);  // no flow control: nothing more may follow
    CHECK_EQ(fake::bus.from_ecu.size(), 1);

    advance(600);  // past the 1 s flow control timeout: transfer dropped
    CHECK_EQ((int)isotp_tx[0].state, (int)ISOTP_IDLE);
    CHECK_EQ(fake::bus.from_ecu.size(), 1);
}

TEST(unknown_service_gets_no_reply) {
    Exchange x = request(0x7DF, {0x08, 0x00});  // service 08 is not implemented
    CHECK_EQ(x.frames.size(), 0);
}

TEST(request_on_a_foreign_can_id_gets_no_reply) {
    Exchange x = request(0x123, {0x01, 0x0C});
    CHECK_EQ(x.frames.size(), 0);
}
