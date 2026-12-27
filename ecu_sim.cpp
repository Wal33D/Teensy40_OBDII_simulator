#include "Print.h"
/*
 * Advanced OBD-II CAN Bus ECU Simulator
 *
 * Original: www.skpang.co.uk
 * Enhanced by: Waleed Judah (Wal33D)
 *
 * This simulator implements the emissions monitoring aspects of OBD-II.
 * OBD-II is primarily an emissions control program mandated by EPA/CARB,
 * not a general diagnostic system. All data provided relates to emissions
 * monitoring and control functions.
 */

#include <Bounce.h>
#include "ecu_sim.h"
#include <FlexCAN_T4.h>
#include "mode_registry.h"
#include "mode_includes.h"

Bounce pushbuttonSW1 = Bounce(SW1, 10);
Bounce pushbuttonSW2 = Bounce(SW2, 10);

FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> can1;  // can1 port 
extern uint16_t flash_led_tick;

// Reply ids of the simulated ECUs, in the order of isotp_tx[]
static const uint16_t ecu_reply_ids[ECU_COUNT] = { PID_REPLY_ENGINE, PID_REPLY_TRANS, PID_REPLY_CHASSIS };

// Reply id of the ECU the current request is addressed to:
// 0 = all of them (functional request on 0x7DF), else 0x7E8, 0x7E9 or 0x7EB
static uint16_t request_target = 0;

// A single-frame answer that goes out some ms after the request, one per ECU
// in the order of ecu_reply_ids[]: see send_frame_later()
typedef struct {
    bool waiting;           // There is a frame to send
    uint32_t start;         // millis() when it was handed over
    uint32_t wait_ms;       // Send it this long after start
    CAN_message_t frame;
} later_frame_t;
static later_frame_t later_frames[ECU_COUNT];

// The services each simulated ECU has. A physical request for any other
// service is refused with 7F <service> 11.
static bool ecu_has_service(uint16_t reply_id, uint8_t service) {
    if (!ModeRegistry::has_mode(service)) {
        return false;                                    // No ECU has it
    }
    switch (reply_id) {
        case PID_REPLY_ENGINE:  return true;             // ECM: every implemented mode
        case PID_REPLY_TRANS:   return service == MODE1 || service == MODE9;  // TCM
        case PID_REPLY_CHASSIS: return service == MODE9; // FPCM
    }
    return false;
}

ecu_simClass::ecu_simClass() {
 
}

uint8_t ecu_simClass::init(uint32_t baud) {
  pinMode(SW1,INPUT_PULLUP);
  pinMode(SW2,INPUT_PULLUP);
  can1.begin();
  can1.setBaudRate(baud);  // 500000 for OBD-II on CAN (the sketch passes it)
  // Receive through the FIFO: 6 frames deep and in the order they came in. The
  // plain mailboxes hold 4 frames of any id, so on a busy bus other traffic
  // could push a request or a flow control frame out. The filters let only the
  // OBD request ids in, as data frames with an 11-bit id. The FIFO interrupt
  // stays off: update() polls, and readFIFO() returns nothing when it is on.
  can1.enableFIFO();
  can1.setFIFOFilter(REJECT_ALL);
  can1.setFIFOFilter(0, PID_REQUEST, STD);           // 0x7DF
  can1.setFIFOFilterRange(1, 0x7E0, 0x7E7, STD);     // The ECUs' own request ids
  can1.mailboxStatus();

  // No multi-frame answer in progress
  for (uint8_t i = 0; i < ECU_COUNT; i++) {
    isotp_tx[i].state = ISOTP_IDLE;
    later_frames[i].waiting = false;
  }

  ecu.dtc = 0;  // No emissions DTCs stored
  digitalWrite(LED_red, LOW);  // MIL off, as Mode 01 PID 01 reports it
  ecu.permanent_dtc = 0;  // No permanent DTCs either (nothing is kept over a power cycle)
  ecu.cleared = 0;  // Monitors complete: the simulated car has been driven since the last clear

  // Initialize Mode 02 freeze frame storage
  // Required by OBD-II to help diagnose intermittent emissions faults
  freeze_frame[0].data_stored = false;
  freeze_frame[1].data_stored = false;

  // Warm engine at idle, until a Mode 01 request moves the driving simulation
  // (modes/mode_01.cpp), which starts again here
  mode_01_reset_simulation();
  ecu.coolant_temp = 95 + 40;   // 95 C, stays there
  ecu.engine_rpm = 612 * 4;
  ecu.vehicle_speed = 0;
  ecu.engine_load = 0x3E;       // 24.3%
  ecu.throttle_position = 0x1E; // 11.8%
  ecu.maf_airflow = 612 / 4;    // 1.53 g/s: 1/16 of the RPM value, as in Mode 01
  ecu.o2_voltage = 0x5A;        // 0.45 V

  return 0;
}

// Store the values Mode 01 reports right now as the freeze frame of `dtc`
static void store_freeze_frame(freeze_frame_t& frame, unsigned int dtc) {
  frame.coolant_temp = ecu.coolant_temp;
  frame.engine_rpm = ecu.engine_rpm;
  frame.throttle_position = ecu.throttle_position;
  frame.vehicle_speed = ecu.vehicle_speed;
  frame.maf_airflow = ecu.maf_airflow;
  frame.o2_voltage = ecu.o2_voltage;
  frame.dtc_code = dtc;
  frame.data_stored = true;
}

void ecu_simClass::update_buttons(void)
{
  if (pushbuttonSW1.update()) 
  {
    if (pushbuttonSW1.fallingEdge()) 
    {
      if(ecu.dtc == 0)
      {
          ecu.dtc = 1;
          ecu.permanent_dtc = 1;  // A confirmed DTC with the MIL on is also stored as permanent
          digitalWrite(LED_red, HIGH);

          // Capture freeze frame data when DTC is triggered
          store_freeze_frame(freeze_frame[0], SIM_DTC_1);  // P0100
          store_freeze_frame(freeze_frame[1], SIM_DTC_2);  // P0200

      }else 
      {
          // The fault is gone and its monitor has passed: the ECU drops the
          // permanent DTCs itself (a scan tool cannot, see Mode 04)
          ecu.dtc = 0;
          ecu.permanent_dtc = 0;
          digitalWrite(LED_red, LOW);

          // The freeze frames go away together with their DTCs
          freeze_frame[0].data_stored = false;
          freeze_frame[1].data_stored = false;
      }
    }
  }
}


uint8_t ecu_simClass::update(void)
{
  CAN_message_t can_MsgRx,can_MsgTx;

  // Answers whose time has come, then any ongoing ISO-TP transfers
  send_due_frames();
  isotp_process_transfers();

  if(can1.readFIFO(can_MsgRx))
  {
     Serial.print(can_MsgRx.id,HEX);Serial.print(" len:");
     Serial.print(can_MsgRx.len);Serial.print(" ");
     Serial.print(can_MsgRx.buf[0]);Serial.print(" ");
     Serial.print(can_MsgRx.buf[1]);Serial.print(" ");
     Serial.print(can_MsgRx.buf[2]);Serial.print(" ");
     Serial.print(can_MsgRx.buf[3]);Serial.print(" ");
     Serial.print(can_MsgRx.buf[4]);Serial.print(" ");
     Serial.print(can_MsgRx.buf[5]);Serial.print(" ");
     Serial.print(can_MsgRx.buf[6]);Serial.print(" ");
     Serial.print(can_MsgRx.buf[7]);Serial.println(" ");
     
     // The simulator is on 11-bit ids and a request is a data frame. The CAN
     // library can also hand over frames with a 29-bit id and remote frames
     // (which carry no data): neither is addressed to a simulated ECU. The
     // filters set in init() keep them out already.
     if (can_MsgRx.flags.extended || can_MsgRx.flags.remote) {
         return 0;
     }

     // Handle ISO-TP Flow Control frames from tester
     // Tester sends flow control on 0x7E0 (ECM), 0x7E1 (TCM), 0x7E3 (FPCM);
     // each one paces the answer of the ECU it is sent to
     if ((can_MsgRx.id >= 0x7E0 && can_MsgRx.id <= 0x7E7) &&
         (can_MsgRx.buf[0] & 0xF0) == ISO_TP_FLOW_CONTROL) {
         if (can_MsgRx.len >= 3) {  // Flow status, block size and STmin are all there
             isotp_handle_flow_control(can_MsgRx.id, can_MsgRx.buf);
         }
         return 0;  // Flow control processed
     }

     // Handle broadcast (0x7DF) and all ECU-specific requests
     // Supports 3 ECUs: ECM (0x7E0), TCM (0x7E1), FPCM (0x7E3)
     if (can_MsgRx.id == PID_REQUEST ||
         can_MsgRx.id == PID_REQUEST_ENGINE ||
         can_MsgRx.id == PID_REQUEST_TRANS ||
         can_MsgRx.id == PID_REQUEST_FPCM)  // FPCM request
     {
       digitalWrite(LED_green, HIGH);
       flash_led_tick = 0;

        // First frame: a request longer than one frame. No service here takes
        // more than 7 bytes (SAE J1979), so there is no buffer for one. On an
        // ECU's own id the tester is told so with flow control "overflow" and
        // sends no more. On 0x7DF only single frames are allowed
        // (ISO 15765-2): ignored, as is a first frame that is not a full CAN
        // frame or announces a message that fits in a single frame.
        if ((can_MsgRx.buf[0] & 0xF0) == ISO_TP_FIRST_FRAME) {
            uint16_t message_len = ((can_MsgRx.buf[0] & 0x0F) << 8) | can_MsgRx.buf[1];
            if (can_MsgRx.id != PID_REQUEST && can_MsgRx.len == 8 && message_len > 7) {
                CAN_message_t flowControl;
                flowControl.id = can_MsgRx.id + 8;  // Reply id of the ECU asked
                flowControl.len = 8;
                flowControl.buf[0] = ISO_TP_FLOW_CONTROL | FC_OVERFLOW;  // 0x32
                for (int i = 1; i < 8; i++) flowControl.buf[i] = 0x00;   // Padding
                can1.write(flowControl);
            }
            return 0;
        }

        // What is left has to be a single frame (ISO 15765-2): high nibble 0,
        // low nibble the length of the request, 1 to 7 bytes, all of them
        // inside the frame. Anything else is ignored: length 0, consecutive
        // frames, flow control on 0x7DF, reserved PCI types, a frame too
        // short for its length. Byte 1 is a service only in a valid frame.
        uint8_t request_len = can_MsgRx.buf[0];
        if (request_len < 1 || request_len > 7 || can_MsgRx.len <= request_len) {
            return 0;
        }

        // Who is asked: every ECU (functional, 0x7DF) or the one ECU behind
        // a physical request id (0x7E0 -> 0x7E8, 0x7E1 -> 0x7E9, 0x7E3 -> 0x7EB).
        // The handlers build the answers of all ECUs; send_frame() and
        // send_response() drop those of ECUs that were not asked.
        request_target = (can_MsgRx.id == PID_REQUEST) ? 0 : can_MsgRx.id + 8;

        // An ECU that was still sending an older answer stops when it sends
        // the new one (drop_old_answer() below), and not before: an ECU that
        // stays silent on this request, for want of the service, the PID or
        // the InfoType, goes on sending.

        // Dispatch to registered mode handlers. A physical request for a
        // service the addressed ECU does not have is not dispatched at all
        // (a Mode 04 sent to the transmission ECU must not clear the
        // engine's codes).
        bool handled = false;
        if (request_target == 0 || ecu_has_service(request_target, can_MsgRx.buf[1])) {
            handled = ModeRegistry::dispatch(can_MsgRx, can_MsgTx, this);
        }

        // A service the ECU(s) asked do not have. Functional request: no
        // answer. Physical request: the addressed ECU answers
        // 7F <service> 11 (serviceNotSupported) on its own reply id.
        if (!handled && request_target != 0) {
            uint8_t refusal[3] = { NEGATIVE_RESPONSE, can_MsgRx.buf[1], NRC_SERVICE_NOT_SUPPORTED };
            send_response(refusal, 3, request_target);
        }

       }
    }
   return 0;
}
     
freeze_frame_t freeze_frame[2];  // Global freeze frame storage
isotp_transfer_t isotp_tx[ECU_COUNT];  // ISO-TP transmit context of each ECU
ecu_simClass ecu_sim;

// True when the ECU that answers on reply_id is addressed by the current request
bool ecu_simClass::addressed(uint16_t reply_id) {
    return request_target == 0 || request_target == reply_id;
}

// A new answer of one ECU ends what that ECU was still sending or had waiting:
// the tester has moved on, and no frame of an old answer may turn up in the
// middle of the new exchange. A refusal (7F) is an answer too.
void ecu_simClass::drop_old_answer(uint16_t reply_id) {
    for (uint8_t i = 0; i < ECU_COUNT; i++) {
        if (ecu_reply_ids[i] == reply_id) {
            isotp_tx[i].state = ISOTP_IDLE;
            later_frames[i].waiting = false;
        }
    }
}

// One single-frame answer from the ECU in frame.id, if that ECU was asked
void ecu_simClass::send_frame(const CAN_message_t& frame) {
    if (addressed(frame.id)) {
        drop_old_answer(frame.id);
        can1.write(frame);
    }
}

// The same, wait_ms after the request. update() sends it, so the main loop goes
// on reading the bus meanwhile. When only this ECU was asked there is no other
// answer to keep a distance from: sent at once.
void ecu_simClass::send_frame_later(const CAN_message_t& frame, uint32_t wait_ms) {
    if (!addressed(frame.id)) {
        return;
    }
    drop_old_answer(frame.id);
    if (request_target != 0) {
        can1.write(frame);
        return;
    }
    for (uint8_t i = 0; i < ECU_COUNT; i++) {
        if (ecu_reply_ids[i] == frame.id) {
            later_frames[i].frame = frame;
            later_frames[i].start = millis();
            later_frames[i].wait_ms = wait_ms;
            later_frames[i].waiting = true;
        }
    }
}

// Called from update(): put the answers on the bus whose time has come
void ecu_simClass::send_due_frames(void) {
    for (uint8_t i = 0; i < ECU_COUNT; i++) {
        if (later_frames[i].waiting && millis() - later_frames[i].start >= later_frames[i].wait_ms) {
            later_frames[i].waiting = false;
            can1.write(later_frames[i].frame);
        }
    }
}

// Send one complete response message from one ECU, if that ECU was asked
void ecu_simClass::send_response(const uint8_t* data, uint16_t len, uint16_t can_id) {
    if (len == 0 || len > sizeof(isotp_tx[0].data) || !addressed(can_id)) {
        return;
    }
    drop_old_answer(can_id);

    if (len <= 7) {
        CAN_message_t frame;
        frame.id = can_id;
        frame.len = 8;
        frame.buf[0] = len;  // Single frame, length in the low nibble
        for (uint8_t i = 0; i < 7; i++) {
            frame.buf[i+1] = (i < len) ? data[i] : 0x00;  // Data, then padding
        }
        can1.write(frame);
    } else {
        isotp_start(data, len, can_id);
    }
}

// Mode 03 / 07 / 0A answer of the engine ECU (SAE J1979 on CAN):
// response id, number of DTCs, two bytes per DTC
void ecu_simClass::send_dtc_report(uint8_t response_id, bool stored) {
    uint8_t report[6];
    report[0] = response_id;
    if (!stored) {
        report[1] = 0x00;  // No DTC of this kind
        send_response(report, 2, PID_REPLY_ENGINE);
        return;
    }
    report[1] = 0x02;  // 2 DTCs follow (plain number; the MIL bit is in Mode 01 PID 01)
    report[2] = (SIM_DTC_1 >> 8) & 0xFF;
    report[3] = SIM_DTC_1 & 0xFF;
    report[4] = (SIM_DTC_2 >> 8) & 0xFF;
    report[5] = SIM_DTC_2 & 0xFF;
    send_response(report, 6, PID_REPLY_ENGINE);
}

// ISO-TP Implementation Functions (sender side of ISO 15765-2)

// The transfer context of the ECU that answers on reply_id
isotp_transfer_t* ecu_simClass::isotp_context(uint16_t reply_id) {
    for (uint8_t i = 0; i < ECU_COUNT; i++) {
        if (ecu_reply_ids[i] == reply_id) {
            return &isotp_tx[i];
        }
    }
    return NULL;  // Not one of the simulated ECUs
}

// Start a multi-frame answer of one ECU: first frame out, then wait for flow control
void ecu_simClass::isotp_start(const uint8_t* data, uint16_t len, uint16_t reply_id) {
    isotp_transfer_t* tx = isotp_context(reply_id);
    if (tx == NULL || len < 8 || len > sizeof(tx->data)) {
        return;
    }

    tx->total_len = len;
    tx->seq_num = 1;
    tx->block_size = 0;
    tx->blocks_sent = 0;
    tx->st_min = 0;
    tx->response_id = reply_id;
    memcpy(tx->data, data, len);

    CAN_message_t msg;
    msg.id = reply_id;
    msg.len = 8;
    msg.buf[0] = 0x10 | ((len >> 8) & 0x0F);  // First frame with length high nibble
    msg.buf[1] = len & 0xFF;                  // Length low byte

    // Copy first 6 bytes of data
    for(int i = 0; i < 6; i++) {
        msg.buf[i+2] = tx->data[i];
    }

    tx->offset = 6;  // We've sent 6 bytes
    tx->state = ISOTP_WAIT_FC;  // Wait for flow control
    tx->fc_wait_start = millis();

    can1.write(msg);
}

// Flow control from the tester. request_id is the id it came in on:
// 0x7E0 paces the ECM's answer, 0x7E1 the TCM's, 0x7E3 the FPCM's.
void ecu_simClass::isotp_handle_flow_control(uint16_t request_id, const uint8_t* data) {
    isotp_transfer_t* tx = isotp_context(request_id + 8);
    if(tx == NULL || (tx->state != ISOTP_WAIT_FC && tx->state != ISOTP_WAIT_NEXT_FC)) {
        return;  // No such ECU, or it is not waiting for flow control
    }

    uint8_t fs = data[0] & 0x0F;  // Flow Status

    if(fs == FC_CONTINUE) {  // Continue to send
        tx->block_size = data[1];  // 0 means send all remaining
        tx->st_min = data[2];      // Minimum separation time
        tx->blocks_sent = 0;
        tx->state = ISOTP_SENDING_CF;
        tx->last_frame_time = millis();
    } else if(fs == FC_WAIT) {  // Wait
        // Keep waiting, and the timeout starts again with every wait frame
        tx->fc_wait_start = millis();
    } else {
        // Overflow (2): the tester cannot take the message. The answer is
        // dropped and the ECU is ready for the next request. The reserved
        // flow status values (3-F) end the transfer the same way.
        tx->state = ISOTP_IDLE;
    }
}

void ecu_simClass::isotp_send_consecutive_frame(isotp_transfer_t& tx) {
    if(tx.state != ISOTP_SENDING_CF || tx.offset >= tx.total_len) {
        return;
    }

    // Check timing requirement
    uint32_t now = millis();
    uint32_t elapsed = now - tx.last_frame_time;

    // Separation time asked for by the tester (ISO 15765-2), here in whole ms:
    //   00 to 7F   0 to 127 ms
    //   F1 to F9   100 to 900 us, sent as 1 to 9 ms
    //   the rest   reserved, to be taken as the longest time, 127 ms
    // STmin runs from the end of one frame to the start of the next, but
    // last_frame_time is when the frame was handed to the CAN controller. 1 ms
    // more covers the time the frame is on the bus (about 0.23 ms).
    uint32_t required_delay;
    if(tx.st_min == 0) {
        required_delay = 0;
    } else if(tx.st_min <= 0x7F) {
        required_delay = tx.st_min + 1;
    } else if(tx.st_min >= 0xF1 && tx.st_min <= 0xF9) {
        required_delay = tx.st_min - 0xF0;  // Already longer than asked, frame time included
    } else {
        required_delay = 0x7F + 1;
    }
    // Never less than 1 ms between the consecutive frames of one ECU, also
    // when the tester allows STmin = 0: three ECUs sending as fast as the
    // main loop runs would hand the CAN controller frames faster than the
    // bus can take them. Sending slower than STmin is allowed.
    if(required_delay < 1) {
        required_delay = 1;
    }

    if(elapsed < required_delay) {
        return;  // Not time yet
    }

    CAN_message_t msg;
    msg.id = tx.response_id;
    msg.len = 8;
    msg.buf[0] = 0x20 | (tx.seq_num & 0x0F);  // Consecutive frame

    // Copy up to 7 bytes of data
    int bytes_to_copy = min(7, tx.total_len - tx.offset);
    for(int i = 0; i < 7; i++) {
        if(i < bytes_to_copy) {
            msg.buf[i+1] = tx.data[tx.offset + i];
        } else {
            msg.buf[i+1] = 0x00;  // Padding
        }
    }

    tx.offset += bytes_to_copy;
    tx.seq_num = (tx.seq_num + 1) & 0x0F;
    tx.blocks_sent++;
    tx.last_frame_time = now;

    can1.write(msg);

    // Check if we've sent all data
    if(tx.offset >= tx.total_len) {
        tx.state = ISOTP_IDLE;  // Transfer complete
    }
    // Check if we need to wait for next flow control
    else if(tx.block_size > 0 && tx.blocks_sent >= tx.block_size) {
        tx.state = ISOTP_WAIT_NEXT_FC;
        tx.fc_wait_start = now;
    }
}

void ecu_simClass::isotp_process_transfers(void) {
    for (uint8_t i = 0; i < ECU_COUNT; i++) {
        isotp_transfer_t& tx = isotp_tx[i];

        // Timeout check for flow control: the tester stayed silent, drop the answer
        if((tx.state == ISOTP_WAIT_FC || tx.state == ISOTP_WAIT_NEXT_FC) &&
           (millis() - tx.fc_wait_start) > ISO_TP_FC_TIMEOUT) {
            tx.state = ISOTP_IDLE;
        }

        // Continue sending consecutive frames if in progress
        if(tx.state == ISOTP_SENDING_CF) {
            isotp_send_consecutive_frame(tx);
        }
    }
}
