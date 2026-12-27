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

// A frame that no ECU takes as a request does not disturb a running answer.
TEST(isotp_ignored_frames_do_not_stop_a_running_answer) {
    const std::vector<std::vector<uint8_t>> ignored = {
        {0x00},                    // no length
        {0x02, 0x3E, 0x80},        // TesterPresent, no answer wanted
        {0x01, 0x05},              // a service no ECU has
        {0x21, 0x01, 0x0C},        // consecutive frame of nothing
        {0x40, 0x04},              // reserved PCI type
    };
    for (const std::vector<uint8_t>& frame : ignored) {
        send_raw(0x7DF, {0x02, 0x09, 0x08});  // 43 bytes: six consecutive frames
        size_t first = fake::bus.from_ecu.size();
        send_raw(0x7E0, {0x30, 0x02, 0x00});  // two of them, then wait
        advance(5);
        CHECK_EQ(send_raw(0x7DF, frame).size(), 0);
        send_raw(0x7E0, fc_continue);
        advance(10);
        CHECK_EQ(frames_since(first), "7E8:21 7E8:22 7E8:23 7E8:24 7E8:25 7E8:26");
    }
}

// Service 03 on 7DF is for the engine ECU: it ends that ECU's answer, the
// other two do not have the service and finish theirs.
TEST(isotp_functional_request_stops_only_the_ecus_that_have_the_service) {
    send_raw(0x7DF, {0x02, 0x09, 0x04});  // three first frames
    size_t first = fake::bus.from_ecu.size();
    CHECK_EQ(send_raw(0x7DF, {0x01, 0x03}).size(), 1);  // 43 00
    for (uint32_t id : {0x7E0, 0x7E1, 0x7E3}) send_raw(id, fc_continue);
    advance(10);
    std::string sent = frames_since(first);
    CHECK_EQ(sent.substr(0, 6), "7E8:02");
    CHECK_EQ(sent.find("7E8:21"), std::string::npos);
    CHECK(sent.find("7E9:21") != std::string::npos && sent.find("7E9:22") != std::string::npos);
    CHECK(sent.find("7EB:21") != std::string::npos && sent.find("7EB:22") != std::string::npos);
}

// On its own request id an ECU answers a service it does not have with a
// refusal; the old answer must not go on behind it.
TEST(isotp_refused_physical_request_ends_the_answer_of_that_ecu) {
    send_raw(0x7E1, {0x02, 0x09, 0x04});
    size_t first = fake::bus.from_ecu.size();
    send_raw(0x7E1, {0x01, 0x03});  // 7F 03 11
    send_raw(0x7E1, fc_continue);
    advance(10);
    CHECK_EQ(frames_since(first), "7E9:03");
}

// A request an ECU has nothing to say to does not end the answer it is still
// sending, although it has the service: a PID or InfoType it lacks, or none.
TEST(isotp_request_an_ecu_stays_silent_on_does_not_stop_its_answer) {
    const std::string engine = "7E8:21 7E8:22", trans = "7E9:21 7E9:22", pump = "7EB:21 7EB:22";
    struct { uint32_t id; std::vector<uint8_t> frame; std::string go_on; } cases[] = {
        {0x7DF, {0x01, 0x09}, engine + " " + trans + " " + pump},        // no InfoType
        {0x7DF, {0x02, 0x09, 0xFF}, engine + " " + trans + " " + pump},  // no ECU has it
        {0x7DF, {0x02, 0x01, 0x0C}, "7E8:04 " + trans + " " + pump},     // the engine answers
        {0x7DF, {0x02, 0x06, 0xFF}, engine + " " + trans + " " + pump},
        {0x7DF, {0x02, 0x02, 0x0C}, engine + " " + trans + " " + pump},  // no freeze frame
        {0x7E0, {0x01, 0x02}, engine + " " + trans + " " + pump},
        {0x7E1, {0x02, 0x09, 0x02}, engine + " " + trans + " " + pump},  // the VIN is the engine's
    };
    for (const auto& c : cases) {
        sim_reset();
        send_raw(0x7DF, {0x02, 0x09, 0x04});  // three first frames
        size_t first = fake::bus.from_ecu.size();
        send_raw(c.id, c.frame);
        for (uint32_t id : {0x7E0, 0x7E1, 0x7E3}) {
            send_raw(id, fc_continue);
            advance(5);
        }
        std::string sent = frames_since(first);
        if (sent != c.go_on)
            test_fail(__FILE__, __LINE__, "after " + hex(c.frame) + ": " + sent);
    }
}

TEST(isotp_vin_is_completed_after_a_request_without_an_answer) {
    send_raw(0x7E0, {0x02, 0x09, 0x02});
    size_t first = fake::bus.from_ecu.size();
    CHECK_EQ(send_raw(0x7E0, {0x01, 0x02}).size(), 0);
    send_raw(0x7E0, {0x30, 0x01, 0x00});  // one consecutive frame, then wait
    advance(5);
    CHECK_EQ(send_raw(0x7E0, {0x01, 0x02}).size(), 0);  // and in the middle of it
    send_raw(0x7E0, fc_continue);
    advance(5);
    CHECK_EQ(frames_since(first), "7E8:21 7E8:22");
}

// A request on one ECU's own id leaves the answers of the other ECUs alone, also
// when the handler builds an answer for each of them (01 00, 01 04 05, 09 00).
TEST(isotp_physical_request_does_not_stop_the_other_ecus) {
    for (const std::vector<uint8_t>& frame : std::vector<std::vector<uint8_t>>{
             {0x02, 0x01, 0x00}, {0x02, 0x01, 0x05}, {0x03, 0x01, 0x04, 0x05},
             {0x02, 0x09, 0x00}, {0x02, 0x09, 0x04}}) {
        for (uint32_t asked : {0x7E0, 0x7E1}) {
            uint32_t other = (asked == 0x7E0) ? 0x7E1 : 0x7E0;
            sim_reset();
            send_raw(0x7DF, {0x02, 0x09, 0x04});  // three first frames
            CHECK_EQ(send_raw(asked, frame).size(), 1);
            size_t first = fake::bus.from_ecu.size();
            send_raw(other, fc_continue);
            advance(5);
            CHECK_EQ(frames_since(first), other == 0x7E0 ? "7E8:21 7E8:22" : "7E9:21 7E9:22");
        }
    }
}

// Flow control is for an ECU that waits for it. One that comes while consecutive
// frames are going out changes nothing: not the answer, not its pace.
TEST(isotp_flow_control_while_sending_is_ignored) {
    for (const std::vector<uint8_t>& stray : {fc_overflow, fc_wait, fc_continue}) {
        sim_reset();
        send_raw(0x7E0, {0x02, 0x09, 0x08});  // 43 bytes: six consecutive frames
        send_raw(0x7E0, {0x30, 0x00, 0x13});  // 20 ms from frame to frame
        size_t first = fake::bus.from_ecu.size();
        advance(30);
        CHECK_EQ(frames_since(first), "7E8:21");
        send_raw(0x7E0, stray);
        advance(200);
        CHECK_EQ(frames_since(first), "7E8:21 7E8:22 7E8:23 7E8:24 7E8:25 7E8:26");
        for (size_t i = first + 1; i < fake::bus.sent_ms.size(); i++)
            CHECK_EQ(fake::bus.sent_ms[i] - fake::bus.sent_ms[i - 1], 20);
    }
}

// Flow status 3 to F is reserved: the transfer ends, as with an overflow.
TEST(isotp_reserved_flow_status_ends_the_transfer) {
    for (int status = 0x33; status <= 0x3F; status++) {
        send_raw(0x7E0, {0x02, 0x09, 0x08});
        size_t first = fake::bus.from_ecu.size();
        send_raw(0x7E0, {(uint8_t)status, 0x00, 0x00});
        send_raw(0x7E0, fc_continue);
        advance(10);
        if (fake::bus.from_ecu.size() != first)
            test_fail(__FILE__, __LINE__, "after " + hex({(uint8_t)status}) + ": " + frames_since(first));
    }
}

// Between two blocks the tester can ask for a pause just as after the first frame.
TEST(isotp_wait_between_blocks_keeps_the_answer) {
    send_raw(0x7E0, {0x02, 0x09, 0x08});
    size_t first = fake::bus.from_ecu.size();
    send_raw(0x7E0, {0x30, 0x02, 0x00});  // two frames per block
    advance(5);
    for (int i = 0; i < 3; i++) {
        advance(700);  // each wait gives another second
        send_raw(0x7E0, fc_wait);
    }
    advance(700);
    CHECK_EQ(frames_since(first), "7E8:21 7E8:22");
    send_raw(0x7E0, {0x30, 0x02, 0x00});
    advance(5);
    send_raw(0x7E0, {0x30, 0x02, 0x00});
    advance(5);
    CHECK_EQ(frames_since(first), "7E8:21 7E8:22 7E8:23 7E8:24 7E8:25 7E8:26");
}

TEST(isotp_silence_between_blocks_ends_the_answer_after_1_s) {
    for (int silence : {950, 1050}) {
        send_raw(0x7E0, {0x02, 0x09, 0x08});
        size_t first = fake::bus.from_ecu.size();
        send_raw(0x7E0, {0x30, 0x02, 0x00});
        advance(5);
        advance(silence);
        send_raw(0x7E0, {0x30, 0x02, 0x00});
        advance(5);
        CHECK_EQ(frames_since(first), silence < 1000 ? "7E8:21 7E8:22 7E8:23 7E8:24" : "7E8:21 7E8:22");
    }
}

// That second runs from the end of the block, not from the first frame: a block
// of three frames 128 ms apart takes 384 ms of its own.
TEST(isotp_wait_between_blocks_counts_from_the_end_of_the_block) {
    send_raw(0x7E0, {0x02, 0x09, 0x08});
    size_t first = fake::bus.from_ecu.size();
    send_raw(0x7E0, {0x30, 0x03, 0x7F});
    advance(1100);
    CHECK_EQ(frames_since(first), "7E8:21 7E8:22 7E8:23");
    send_raw(0x7E0, fc_continue);
    advance(10);
    CHECK_EQ(frames_since(first), "7E8:21 7E8:22 7E8:23 7E8:24 7E8:25 7E8:26");
}

// A request longer than one frame is refused with an overflow (32). That is not
// an answer: the one that is running goes on.
TEST(isotp_refused_first_frame_does_not_stop_a_running_answer) {
    send_raw(0x7E0, {0x02, 0x09, 0x08});
    size_t first = fake::bus.from_ecu.size();
    send_raw(0x7E0, {0x30, 0x02, 0x00});
    advance(5);
    send_raw(0x7E0, {0x10, 0x08, 0x01, 0x0C, 0x0D, 0x05, 0x04, 0x11});
    send_raw(0x7E0, fc_continue);
    advance(10);
    CHECK_EQ(frames_since(first), "7E8:21 7E8:22 7E8:32 7E8:23 7E8:24 7E8:25 7E8:26");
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

// Time from one consecutive frame to the next, in ms, for one separation time
// byte (STmin) of the flow control; -1 when they are not all the same.
static int consecutive_frame_gap(uint8_t st_min) {
    sim_reset();
    send_raw(0x7E0, {0x02, 0x09, 0x08});  // 43 bytes: six consecutive frames
    send_raw(0x7E0, {0x30, 0x00, st_min});
    advance(2000);
    const std::vector<uint32_t>& sent = fake::bus.sent_ms;
    if (sent.size() != 7) return -1;
    int gap = (int)(sent[2] - sent[1]);
    for (size_t i = 3; i < sent.size(); i++)
        if ((int)(sent[i] - sent[i - 1]) != gap) return -1;
    return gap;
}

// F1 to F9 ask for 100 to 900 microseconds. The simulator counts in ms and
// waits 1 to 9 ms: longer than asked is allowed, shorter is not.
TEST(isotp_separation_times_below_1_ms_wait_1_to_9_ms) {
    for (int st_min = 0xF1; st_min <= 0xF9; st_min++)
        CHECK_EQ(consecutive_frame_gap((uint8_t)st_min), st_min - 0xF0);
}

// STmin counts from the end of one frame to the start of the next. The
// simulator only knows when it handed a frame to the CAN controller, so it
// waits 1 ms more than asked: a full frame is on the bus for about 0.23 ms.
TEST(isotp_separation_time_counts_from_the_end_of_the_frame) {
    CHECK_EQ(consecutive_frame_gap(0x01), 2);
    CHECK_EQ(consecutive_frame_gap(0x14), 21);
    CHECK_EQ(consecutive_frame_gap(0x7F), 128);
}

// 80 to F0 and FA to FF are reserved: ISO 15765-2 takes them as 7F, 127 ms.
TEST(isotp_reserved_separation_times_wait_as_long_as_7F) {
    for (int st_min : {0x80, 0xA5, 0xF0, 0xFA, 0xFF})
        CHECK_EQ(consecutive_frame_gap((uint8_t)st_min), 128);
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
