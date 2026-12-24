// The ISO-TP (ISO 15765-2) sender of multi-frame answers.
//   first frame      10 LL ...          the ECU then waits for flow control
//   flow control     30 BS ST           from the tester, on the ECU's request id:
//                    30 = continue, 31 = wait, 32 = overflow (abort)
//   consecutive      21 .. 22 .. ...
// Each of the three ECUs sends its own answer independently of the others.
#include "harness.h"

namespace {

const std::vector<uint8_t> fc_continue = {0x30, 0x00, 0x00};
const std::vector<uint8_t> fc_wait = {0x31, 0x00, 0x00};
const std::vector<uint8_t> fc_overflow = {0x32, 0x00, 0x00};

// Frames sent since `from`, as "7E8:10 7E9:10 7E8:21" (CAN id and PCI byte).
std::string frames_since(size_t from) {
    std::string text;
    for (size_t i = from; i < fake::bus.from_ecu.size(); i++) {
        char one[16];
        snprintf(one, sizeof(one), "%s%03X:%02X", text.empty() ? "" : " ",
                 (unsigned)fake::bus.from_ecu[i].id, fake::bus.from_ecu[i].buf[0]);
        text += one;
    }
    return text;
}

}  // namespace

TEST(isotp_overflow_flow_control_aborts_only_that_transfer) {
    std::vector<CAN_message_t> sent = send_raw(0x7DF, {0x02, 0x09, 0x02});
    CHECK_EQ(sent.size(), 1);  // first frame of the VIN answer

    // The tester cannot take the message: the transfer ends there.
    CHECK_EQ(send_raw(0x7E0, fc_overflow).size(), 0);
    CHECK_EQ(send_raw(0x7E0, fc_continue).size(), 0);
    advance(50);
    CHECK_EQ(fake::bus.from_ecu.size(), 1);

    // The next requests are answered as usual, without a reset of the board.
    CHECK_EQ(request(0x7DF, {0x09, 0x02}).bytes(0x7E8).size(), 20);
    CHECK_EQ(request(0x7DF, {0x09, 0x08}).bytes(0x7E8).size(), 43);
    CHECK_EQ(request(0x7DF, {0x09, 0x04}).replies.size(), 3);
    CHECK_EQ(request(0x7E0, {0x09, 0x0A}).bytes(0x7E8).size(), 23);
}

TEST(isotp_wait_flow_control_restarts_the_timeout) {
    send_raw(0x7DF, {0x02, 0x09, 0x02});
    size_t first = fake::bus.from_ecu.size();

    // Three "wait" frames 700 ms apart keep the transfer alive well past the
    // 1 s a silent tester would get.
    for (int i = 0; i < 3; i++) {
        advance(700);
        CHECK_EQ(send_raw(0x7E0, fc_wait).size(), 0);
    }
    advance(700);
    send_raw(0x7E0, fc_continue);
    advance(10);
    CHECK_EQ(frames_since(first), "7E8:21 7E8:22");

    // After a wait frame the tester still has only 1 s to continue.
    send_raw(0x7DF, {0x02, 0x09, 0x02});
    first = fake::bus.from_ecu.size();
    advance(500);
    send_raw(0x7E0, fc_wait);
    advance(1100);
    send_raw(0x7E0, fc_continue);
    advance(10);
    CHECK_EQ(frames_since(first), "");
}

TEST(isotp_three_ecus_start_their_answers_at_once) {
    // 09 04 on 7DF: every ECU sends its first frame straight away.
    std::vector<CAN_message_t> sent = send_raw(0x7DF, {0x02, 0x09, 0x04});
    CHECK_EQ(sent.size(), 3);
    if (sent.size() != 3) return;
    CHECK_EQ(frame_text(sent[0]).substr(0, 18), "7E8 10 13 49 04 01");
    CHECK_EQ(frame_text(sent[1]).substr(0, 18), "7E9 10 13 49 04 01");
    CHECK_EQ(frame_text(sent[2]).substr(0, 18), "7EB 10 13 49 04 01");
    size_t first = fake::bus.from_ecu.size();

    // Flow control on 7E1 moves the transmission ECU's answer and no other.
    send_raw(0x7E1, fc_continue);
    advance(10);
    CHECK_EQ(frames_since(first), "7E9:21 7E9:22");

    // The engine ECU's turn; the fuel pump ECU never gets flow control and
    // gives up after 1 s without sending anything more.
    send_raw(0x7E0, fc_continue);
    advance(3000);
    CHECK_EQ(frames_since(first), "7E9:21 7E9:22 7E8:21 7E8:22");

    // A flow control frame that comes too late starts nothing.
    send_raw(0x7E3, fc_continue);
    advance(10);
    CHECK_EQ(frames_since(first), "7E9:21 7E9:22 7E8:21 7E8:22");
}

TEST(isotp_new_request_replaces_answers_that_were_not_finished) {
    // Three first frames, and the tester walks away without flow control.
    CHECK_EQ(send_raw(0x7DF, {0x02, 0x09, 0x0A}).size(), 3);

    // The next request is answered at once and in full, and nothing of the
    // abandoned answers turns up in it.
    Exchange x = request(0x7DF, {0x09, 0x08});
    CHECK_EQ(x.bytes(0x7E8).size(), 43);
    CHECK_EQ(x.frames.size(), 7);
    for (const CAN_message_t& frame : x.frames) CHECK_EQ((int)frame.id, 0x7E8);

    // Also when the same ECUs are asked again half way through.
    send_raw(0x7DF, {0x02, 0x09, 0x04});
    send_raw(0x7E0, {0x30, 0x01, 0x00});  // block size 1: one consecutive frame, then wait
    advance(5);
    x = request(0x7DF, {0x09, 0x0A});
    CHECK_EQ(x.replies.size(), 3);
    CHECK_EQ(x.bytes(0x7E8).size(), 23);
    CHECK_EQ(x.bytes(0x7E9).size(), 23);
    CHECK_EQ(x.bytes(0x7EB).size(), 23);
    CHECK_EQ(x.frames.size(), 12);  // three ECUs x (first frame + three consecutive frames)
}

TEST(isotp_block_size_and_separation_time_are_kept_per_ecu) {
    send_raw(0x7DF, {0x02, 0x09, 0x0A});  // 23 bytes each: first frame + 3 consecutive frames
    size_t first = fake::bus.from_ecu.size();

    send_raw(0x7E0, {0x30, 0x02, 0x00});  // engine: two frames per block
    send_raw(0x7E1, {0x30, 0x00, 0x14});  // transmission: 20 ms between frames
    advance(15);
    CHECK_EQ(frames_since(first), "7E8:21 7E8:22");
    advance(60);
    CHECK_EQ(frames_since(first), "7E8:21 7E8:22 7E9:21 7E9:22 7E9:23");
    send_raw(0x7E0, {0x30, 0x02, 0x00});
    advance(5);
    CHECK_EQ(frames_since(first), "7E8:21 7E8:22 7E9:21 7E9:22 7E9:23 7E8:23");
}

// STmin = 0 lets the ECU send as fast as it likes. The simulator still leaves
// 1 ms between the consecutive frames of one ECU, so the three ECUs together
// cannot flood the CAN controller.
TEST(isotp_consecutive_frames_of_one_ecu_are_1_ms_apart) {
    send_raw(0x7DF, {0x02, 0x09, 0x08});  // 43 bytes: six consecutive frames
    send_raw(0x7E0, fc_continue);
    size_t first = fake::bus.from_ecu.size();

    for (int pass = 0; pass < 5; pass++) ecu_sim.update();  // main loop passes, no time passes
    CHECK(fake::bus.from_ecu.size() - first <= 1);

    advance(10);
    CHECK_EQ(frames_since(first), "7E8:21 7E8:22 7E8:23 7E8:24 7E8:25 7E8:26");
}
