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
  can1.setMBFilter(ACCEPT_ALL);
  can1.distribute();
  can1.mailboxStatus();

  // No multi-frame answer in progress
  for (uint8_t i = 0; i < ECU_COUNT; i++) {
    isotp_tx[i].state = ISOTP_IDLE;
  }

  ecu.dtc = 0;  // No emissions DTCs stored
  ecu.permanent_dtc = 0;  // No permanent DTCs either (nothing is kept over a power cycle)
  ecu.cleared = 0;  // Monitors complete: the simulated car has been driven since the last clear

  // Initialize Mode 02 freeze frame storage
  // Required by OBD-II to help diagnose intermittent emissions faults
  freeze_frame[0].data_stored = false;
  freeze_frame[1].data_stored = false;

  // Initialize with realistic idle values from real Mercedes-Benz
  // These represent a warmed-up engine meeting emissions standards
  ecu.coolant_temp = 95 + 40;  // 95°C - optimal for catalytic converter
  ecu.engine_rpm = 614 * 4;    // 614 RPM - typical idle for emissions
  ecu.vehicle_speed = 0;        // 0 km/h - stationary
  ecu.throttle_position = 30;   // 11.8% - idle throttle for emissions
  ecu.maf_airflow = 0;          // Will be calculated dynamically
  ecu.o2_voltage = 0x3C;        // 0.3V - indicates proper combustion

  return 0;
}
void ecu_simClass::update_pots(void) 
{
  ecu.engine_rpm = 0xffff - map(analogRead(AN1), 0, 1023, 0, 0xffff);
  ecu.vehicle_speed = 0xff - map(analogRead(AN3), 0, 1023, 0, 0xff);
  ecu.coolant_temp =  0xff - map(analogRead(AN2), 0, 1023, 0, 0xff);
  ecu.maf_airflow = 0xffff - map(analogRead(AN4), 0, 1023, 0, 0xffff);
  ecu.throttle_position = 0xff - map(analogRead(AN5), 0, 1023, 0, 0xff);
  ecu.o2_voltage = 0xffff - map(analogRead(AN6), 0, 1023, 0, 0xffff);
 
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
          freeze_frame[0].coolant_temp = ecu.coolant_temp;
          freeze_frame[0].engine_rpm = ecu.engine_rpm;
          freeze_frame[0].throttle_position = ecu.throttle_position;
          freeze_frame[0].vehicle_speed = ecu.vehicle_speed;
          freeze_frame[0].maf_airflow = ecu.maf_airflow;
          freeze_frame[0].o2_voltage = ecu.o2_voltage;
          freeze_frame[0].data_stored = true;
          freeze_frame[0].dtc_code = SIM_DTC_1;  // P0100

          freeze_frame[1].coolant_temp = ecu.coolant_temp;
          freeze_frame[1].engine_rpm = ecu.engine_rpm;
          freeze_frame[1].throttle_position = ecu.throttle_position;
          freeze_frame[1].vehicle_speed = ecu.vehicle_speed;
          freeze_frame[1].maf_airflow = ecu.maf_airflow;
          freeze_frame[1].o2_voltage = ecu.o2_voltage;
          freeze_frame[1].data_stored = true;
          freeze_frame[1].dtc_code = SIM_DTC_2;  // P0200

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

  // Process any ongoing ISO-TP transfers
  isotp_process_transfers();

  if(can1.readMB(can_MsgRx))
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
     // library also hands over frames with a 29-bit id and remote frames
     // (which carry no data): neither is addressed to a simulated ECU.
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

       // Check if this is an ISO-TP First Frame from tester (for receiving multi-frame requests)
       if ((can_MsgRx.buf[0] & 0xF0) == ISO_TP_FIRST_FRAME) {
           // Multi-frame request from tester - send flow control
           // Determine which ECU should respond based on request ID
           uint16_t response_id = PID_REPLY_ENGINE;  // Default to ECM
           if (can_MsgRx.id == PID_REQUEST_TRANS) {
               response_id = PID_REPLY_TRANS;  // TCM
           } else if (can_MsgRx.id == PID_REQUEST_FPCM) {
               response_id = PID_REPLY_CHASSIS;  // FPCM
           }

           CAN_message_t flowControl;
           flowControl.id = response_id;
           flowControl.len = 8;
           flowControl.buf[0] = ISO_TP_FLOW_CONTROL | FC_CONTINUE;  // 0x30 - Continue to send
           flowControl.buf[1] = ISO_TP_BS;        // Block size (0 = send all)
           flowControl.buf[2] = ISO_TP_STMIN;     // Separation time (10ms)
           for(int i = 3; i < 8; i++) flowControl.buf[i] = 0x00;  // Padding
           can1.write(flowControl);

           // For now, we don't process multi-frame requests from tester
           // This would be needed for Mode 0x2E (DynamicallyDefineDataIdentifier) etc.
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

        // A new request ends what the ECUs that take it were still sending:
        // the tester has moved on, and no frame of an old answer may turn
        // up in the middle of the new exchange. On 0x7DF an ECU without the
        // service ignores the request and goes on sending (TesterPresent
        // 3E 80 stops nobody). On its own request id it answers in any case,
        // if only with a refusal, so the old answer ends there too.
        for (uint8_t i = 0; i < ECU_COUNT; i++) {
            if (addressed(ecu_reply_ids[i]) &&
                (request_target != 0 || ecu_has_service(ecu_reply_ids[i], can_MsgRx.buf[1]))) {
                isotp_tx[i].state = ISOTP_IDLE;
            }
        }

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

// One single-frame answer from the ECU in frame.id, if that ECU was asked
void ecu_simClass::send_frame(const CAN_message_t& frame) {
    if (addressed(frame.id)) {
        can1.write(frame);
    }
}

// Send one complete response message from one ECU, if that ECU was asked
void ecu_simClass::send_response(const uint8_t* data, uint16_t len, uint16_t can_id) {
    if (len == 0 || len > sizeof(isotp_tx[0].data) || !addressed(can_id)) {
        return;
    }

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

    // STmin handling: 0x00-0x7F = 0-127ms, 0xF1-0xF9 = 100-900us (we'll treat as 1-9ms)
    uint32_t required_delay = tx.st_min;
    if(tx.st_min >= 0xF1 && tx.st_min <= 0xF9) {
        required_delay = (tx.st_min - 0xF0);  // 1-9ms for simplicity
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
