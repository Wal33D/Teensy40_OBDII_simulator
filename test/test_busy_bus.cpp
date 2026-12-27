// A bus that is not quiet: frames that come in faster than the main loop reads
// them, and other traffic around the OBD requests. The simulator must not block
// while several ECUs answer, and must not lose a request to frames of other ids.
#include "harness.h"

namespace {

CAN_message_t on_wire(uint32_t id, std::initializer_list<uint8_t> bytes) {
    CAN_message_t frame;
    frame.id = id;
    int i = 0;
    for (uint8_t byte : bytes) frame.buf[i++] = byte;
    return frame;
}

void other_traffic(int frames) {
    for (int i = 0; i < frames; i++) fake::bus.arrive(on_wire(0x100 + i, {0x02, 0x01, 0x0C}));
}

// "0 7E8, 5 7E9": when each frame came, in ms after `start`, and from whom.
std::string timeline(size_t from, uint32_t start) {
    std::string text;
    for (size_t i = from; i < fake::bus.from_ecu.size(); i++) {
        char one[32];
        snprintf(one, sizeof(one), "%s%u %03X", text.empty() ? "" : ", ",
                 (unsigned)(fake::bus.sent_ms[i] - start), (unsigned)fake::bus.from_ecu[i].id);
        text += one;
    }
    return text;
}

std::string timeline_of(uint32_t id, std::initializer_list<uint8_t> single_frame) {
    size_t from = fake::bus.from_ecu.size();
    uint32_t start = fake::now_ms;
    fake::bus.arrive(on_wire(id, single_frame));
    advance(50);
    return timeline(from, start);
}

}  // namespace

TEST(busy_bus_main_loop_never_waits_while_several_ecus_answer) {
    const std::vector<std::vector<uint8_t>> requests = {
        {0x02, 0x01, 0x00}, {0x02, 0x01, 0x04}, {0x02, 0x01, 0x05},
        {0x07, 0x01, 0x00, 0x04, 0x05, 0x00, 0x04, 0x05},
        {0x02, 0x09, 0x00}, {0x02, 0x09, 0x04}, {0x02, 0x09, 0x06}, {0x02, 0x09, 0x0A},
    };
    for (uint32_t id : {0x7DF, 0x7E0, 0x7E1, 0x7E3}) {
        for (const std::vector<uint8_t>& frame : requests) {
            uint32_t before = fake::now_ms;
            send_raw(id, frame);  // one update(), after which the harness adds 1 ms
            if (fake::now_ms - before != 1)
                test_fail(__FILE__, __LINE__, hex(frame) + " held up update() for " +
                          to_text(fake::now_ms - before - 1) + " ms");
            advance(20);
        }
    }
}

TEST(busy_bus_ecus_answer_5_ms_apart_on_7DF_and_at_once_on_their_own_id) {
    CHECK_EQ(timeline_of(0x7DF, {0x02, 0x01, 0x00}), "0 7E8, 5 7E9");
    CHECK_EQ(timeline_of(0x7DF, {0x02, 0x01, 0x04}), "0 7E8, 5 7E9");
    CHECK_EQ(timeline_of(0x7DF, {0x02, 0x01, 0x05}), "0 7E8, 5 7E9");
    CHECK_EQ(timeline_of(0x7DF, {0x02, 0x09, 0x00}), "0 7E8, 5 7E9, 10 7EB");
    CHECK_EQ(timeline_of(0x7DF, {0x02, 0x09, 0x06}), "0 7E8, 5 7E9, 10 7EB");

    CHECK_EQ(timeline_of(0x7E1, {0x02, 0x01, 0x00}), "0 7E9");
    CHECK_EQ(timeline_of(0x7E1, {0x02, 0x09, 0x00}), "0 7E9");
    CHECK_EQ(timeline_of(0x7E3, {0x02, 0x09, 0x06}), "0 7EB");
}

// An answer still waiting for its time ends like a multi-frame answer does:
// when its ECU answers a new request, and not when the request is for others.
TEST(busy_bus_new_request_drops_an_answer_that_was_still_waiting) {
    send_raw(0x7DF, {0x02, 0x01, 0x00});
    std::vector<CAN_message_t> sent = send_raw(0x7E1, {0x02, 0x01, 0x05});
    CHECK_EQ(sent.size(), 1);
    if (sent.size() == 1) CHECK_EQ(frame_text(sent[0]), "7E9 03 41 05 87 00 00 00 00");
    size_t count = fake::bus.from_ecu.size();
    advance(20);
    CHECK_EQ(fake::bus.from_ecu.size(), count);

    // Service 03 is for the engine ECU: the transmission ECU still answers.
    send_raw(0x7DF, {0x02, 0x01, 0x00});
    count = fake::bus.from_ecu.size();
    CHECK_EQ(send_raw(0x7DF, {0x01, 0x03}).size(), 1);
    advance(20);
    CHECK_EQ(fake::bus.from_ecu.size(), count + 2);
    CHECK_EQ(frame_text(fake::bus.from_ecu.back()), "7E9 06 41 00 18 00 00 00 00");
}

// The transmission ECU has service 01 but not PID 0C: it says nothing to 01 0C,
// so its answer to the request before that still goes out, at its own time.
TEST(busy_bus_request_an_ecu_stays_silent_on_keeps_its_waiting_answer) {
    uint32_t start = fake::now_ms;
    send_raw(0x7DF, {0x02, 0x01, 0x00});
    advance(1);
    send_raw(0x7DF, {0x02, 0x01, 0x0C});  // 2 ms after 01 00
    advance(20);
    CHECK_EQ(timeline(0, start), "0 7E8, 2 7E8, 5 7E9");
    CHECK_EQ(frame_text(fake::bus.from_ecu.back()), "7E9 06 41 00 18 00 00 00 00");
}

// A request the ECU does answer replaces the answer that was waiting. Of four
// requests in a row the transmission ECU answers the last one it supports.
TEST(busy_bus_only_a_new_answer_replaces_the_waiting_one) {
    for (uint8_t pid : {0x00, 0x04, 0x05, 0x0C}) fake::bus.arrive(on_wire(0x7DF, {0x02, 0x01, pid}));
    advance(30);
    std::string answers;
    for (const CAN_message_t& frame : fake::bus.from_ecu)
        answers += frame_text(frame).substr(0, 12) + "|";
    CHECK_EQ(answers, "7E8 06 41 00|7E8 03 41 04|7E8 03 41 05|7E8 04 41 0C|7E9 03 41 05|");
}

TEST(busy_bus_other_ids_do_not_push_out_a_request_or_flow_control) {
    other_traffic(10);
    fake::bus.arrive(on_wire(0x7DF, {0x02, 0x09, 0x02}));  // VIN
    other_traffic(10);
    advance(30);
    CHECK_EQ(fake::bus.from_ecu.size(), 1);  // first frame

    other_traffic(10);
    fake::bus.arrive(on_wire(0x7E0, {0x30, 0x00, 0x00}));
    other_traffic(10);
    advance(30);
    CHECK_EQ(fake::bus.from_ecu.size(), 3);  // and the two consecutive frames
}

TEST(busy_bus_six_requests_in_a_row_are_answered_in_order) {
    fake::bus.arrive(on_wire(0x7E0, {0x02, 0x01, 0x05}));
    fake::bus.arrive(on_wire(0x7E1, {0x02, 0x01, 0x05}));
    fake::bus.arrive(on_wire(0x7E3, {0x02, 0x09, 0x06}));
    fake::bus.arrive(on_wire(0x7E0, {0x02, 0x01, 0x1C}));
    fake::bus.arrive(on_wire(0x7E1, {0x02, 0x09, 0x06}));
    fake::bus.arrive(on_wire(0x7DF, {0x01, 0x03}));
    advance(10);
    std::string answers;
    for (const CAN_message_t& frame : fake::bus.from_ecu)
        answers += frame_text(frame).substr(0, 12) + "|";
    CHECK_EQ(answers, "7E8 03 41 05|7E9 03 41 05|7EB 07 49 06|7E8 03 41 1C|7E9 07 49 06|7E8 02 43 00|");
}

// Only 7DF and 7E0 to 7E7 are let in, as data frames with an 11-bit id.
TEST(busy_bus_receive_filter_takes_the_obd_request_ids_only) {
    for (uint32_t id = 0; id <= 0x7FF; id++) {
        fake::bus.to_ecu.clear();
        fake::bus.arrive(on_wire(id, {0x00}));
        size_t expected = (id == 0x7DF || (id >= 0x7E0 && id <= 0x7E7)) ? 1 : 0;
        if (fake::bus.to_ecu.size() != expected)
            test_fail(__FILE__, __LINE__, "id " + frame_text(on_wire(id, {})).substr(0, 3) +
                      (expected ? " is not let in" : " is let in"));
        if (id > 5 && fake::bus.to_ecu.size() != expected) break;  // one line is enough
    }
}
