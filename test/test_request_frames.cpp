// How a frame on a request id is read (ISO 15765-2, 8-byte CAN frames).
//   0L ..      single frame, L = 1..7 bytes, all inside the frame: a request
//   00, 08-0F  no valid length                                     ignored
//   1x LL      first frame: overflow (32) from the ECU asked, ignored on 7DF
//   2x, 3x     consecutive frame, flow control: never a request
//   4x-Fx      reserved PCI types                                  ignored
// Frames with a 29-bit id and remote frames are not for the simulated ECUs.
#include "harness.h"

namespace {

CAN_message_t frame_of(uint32_t id, uint8_t dlc, std::initializer_list<uint8_t> bytes) {
    CAN_message_t frame;
    frame.id = id;
    frame.len = dlc;
    int i = 0;
    for (uint8_t byte : bytes) frame.buf[i++] = byte;
    return frame;
}

// Nothing is sent and the engine's codes and freeze frames are still there.
void check_ignored(const CAN_message_t& frame) {
    size_t answers = send_raw(frame).size();
    bool kept = ecu.dtc == 1 && ecu.cleared == 0 && freeze_frame[0].data_stored &&
                freeze_frame[1].data_stored;
    if (answers != 0 || !kept) {
        test_fail(__FILE__, __LINE__, "DLC " + to_text((int)frame.len) + " " + frame_text(frame) +
                  (answers ? " was answered" : "") + (kept ? "" : " cleared the codes"));
    }
}

}  // namespace

TEST(request_frames_that_are_not_single_frames_do_nothing) {
    press_sw1();  // DTCs and freeze frames in the engine ECU

    for (uint32_t id : {0x7DF, 0x7E0}) {
        for (int pci = 0x00; pci <= 0xFF; pci++) {
            if (pci >= 0x01 && pci <= 0x07) continue;  // the valid single frames
            if ((pci & 0xF0) == 0x10) continue;        // first frames
            check_ignored(frame_of(id, 8, {(uint8_t)pci, 0x04}));        // clear the codes
            check_ignored(frame_of(id, 8, {(uint8_t)pci, 0x01, 0x0C}));  // engine speed
        }
    }

    // Not refused either, by an ECU that does not have the service.
    check_ignored(frame_of(0x7E1, 8, {0x00, 0x04}));
    check_ignored(frame_of(0x7E1, 8, {0x41, 0x04}));

    // The valid frame is still answered.
    std::vector<CAN_message_t> sent = send_raw(0x7DF, {0x01, 0x04});
    CHECK_EQ(sent.size(), 1);
    CHECK_EQ((int)ecu.dtc, 0);
}

TEST(request_frames_shorter_than_their_length_do_nothing) {
    press_sw1();
    check_ignored(frame_of(0x7DF, 0, {0x01, 0x04}));
    check_ignored(frame_of(0x7DF, 1, {0x01, 0x04}));  // byte 1 is not part of the frame
    check_ignored(frame_of(0x7DF, 2, {0x02, 0x01, 0x0C}));
    check_ignored(frame_of(0x7DF, 7, {0x07, 0x01, 0x0C, 0x0D, 0x05, 0x04, 0x11, 0x0F}));

    // Long enough for the request, without the padding: answered.
    CHECK_EQ(send_raw(frame_of(0x7DF, 3, {0x02, 0x01, 0x0C})).size(), 1);
}

TEST(request_frames_with_a_29_bit_id_or_remote_do_nothing) {
    press_sw1();
    for (uint32_t id : {0x7DF, 0x7E0}) {
        CAN_message_t extended = frame_of(id, 8, {0x01, 0x04});
        extended.flags.extended = true;
        check_ignored(extended);

        CAN_message_t remote = frame_of(id, 8, {0x01, 0x04});
        remote.flags.remote = true;
        check_ignored(remote);
    }
}

TEST(request_frames_flow_control_must_be_a_whole_11_bit_data_frame) {
    send_raw(0x7E0, {0x02, 0x09, 0x02});  // VIN: first frame, waits for flow control
    size_t first = fake::bus.from_ecu.size();

    CAN_message_t flow_control = frame_of(0x7E0, 8, {0x30, 0x00, 0x00});
    flow_control.flags.extended = true;
    send_raw(flow_control);
    flow_control.flags.extended = false;
    flow_control.len = 1;  // no block size, no separation time
    send_raw(flow_control);
    advance(10);
    CHECK_EQ(fake::bus.from_ecu.size(), first);

    flow_control.len = 3;
    send_raw(flow_control);
    advance(10);
    CHECK_EQ(fake::bus.from_ecu.size(), first + 2);
}

// The bytes behind the length are padding, whatever they hold.
TEST(request_frames_without_a_pid_get_no_answer) {
    press_sw1();
    for (uint32_t id : {0x7DF, 0x7E0}) {
        for (uint8_t service : {0x01, 0x02, 0x06, 0x09}) {
            for (uint8_t behind : {0x00, 0x02, 0x04, 0x0C, 0x55, 0xAA}) {
                check_ignored(frame_of(id, 8, {0x01, service, behind}));
            }
        }
        check_ignored(frame_of(id, 2, {0x01, 0x01}));  // no padding at all
    }

    // Services 03, 07 and 0A have no PID: length 1 is the whole request.
    for (uint8_t service : {0x03, 0x07, 0x0A}) {
        CHECK_EQ(request(0x7DF, {service}).count(0x7E8), 1);
    }
}

// No request here is longer than 7 bytes. A first frame gets "overflow" from
// the ECU it is sent to, never "continue"; on 7DF only single frames exist.
TEST(request_frames_first_frame_is_refused_with_overflow_or_ignored) {
    press_sw1();
    const std::initializer_list<uint8_t> first = {0x10, 0x08, 0x01, 0x0C, 0x0D, 0x05, 0x04, 0x11};
    check_ignored(frame_of(0x7DF, 8, first));

    struct { uint32_t id; const char* answer; } ecus[] = {
        {0x7E0, "7E8 32 00 00 00 00 00 00 00"},
        {0x7E1, "7E9 32 00 00 00 00 00 00 00"},
        {0x7E3, "7EB 32 00 00 00 00 00 00 00"},
    };
    for (const auto& ecu_case : ecus) {
        std::vector<CAN_message_t> sent = send_raw(frame_of(ecu_case.id, 8, first));
        CHECK_EQ(sent.size(), 1);
        if (sent.size() == 1) CHECK_EQ(frame_text(sent[0]), ecu_case.answer);
        // A tester that sends the rest all the same gets nothing.
        check_ignored(frame_of(ecu_case.id, 8, {0x21, 0x0F, 0x04}));
    }

    // Not a first frame at all: too short, or a length that needs none.
    check_ignored(frame_of(0x7E0, 7, first));
    check_ignored(frame_of(0x7E0, 8, {0x10, 0x07, 0x01, 0x0C, 0x0D, 0x05, 0x04, 0x11}));
    check_ignored(frame_of(0x7E0, 8, {0x10, 0x00, 0x04}));
}
