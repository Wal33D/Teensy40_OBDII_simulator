/*
 * OBD-II Mode 02 - Freeze Frame Data
 *
 * EMISSIONS MONITORING PURPOSE:
 * Mode 02 provides access to "freeze frame" data - a snapshot of critical
 * emissions-related sensor values captured at the moment a Diagnostic Trouble
 * Code (DTC) is triggered. This is mandated by OBD-II regulations to help
 * diagnose intermittent emissions failures.
 *
 * FREEZE FRAME OVERVIEW:
 * When an emissions-related fault occurs (e.g., misfire, sensor malfunction),
 * the ECU captures a snapshot of all relevant sensor data at that exact moment.
 * This includes:
 * - Engine RPM and vehicle speed
 * - Engine coolant temperature
 * - Throttle position
 * - Mass airflow (MAF)
 * - Oxygen sensor voltage
 *
 * This historical data helps technicians understand the operating conditions
 * when the fault occurred, making it easier to diagnose intermittent problems
 * that may not be present during inspection.
 *
 * REGULATORY CONTEXT:
 * OBD-II regulations (SAE J1979, ISO 15031-5) require all vehicles to store
 * freeze frame data for the most significant emissions-related DTCs. This
 * helps ensure proper diagnosis and repair of emissions control systems.
 */

#include "../mode_registry.h"
#include <FlexCAN_T4.h>

// External CAN bus instance
extern FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> can1;

// External ECU data structures
extern ecu_t ecu;
extern freeze_frame_t freeze_frame[2];

// 0x42, then up to three times PID, frame number and up to 4 data bytes
#define MODE_02_MAX_PAIRS 3
#define MODE_02_MSG_SIZE  (1 + MODE_02_MAX_PAIRS * 6)

/*
 * Write the answer to one PID / frame number pair to `out`: PID, frame
 * number (echo of the request), data. Returns the number of bytes, 0 when
 * there is no answer.
 *
 * Frame Numbers:
 *   0x00 = Freeze frame for first DTC
 *   0x01 = Freeze frame for second DTC
 */
static uint8_t mode_02_answer_pair(uint8_t pid, uint8_t frame_num, uint8_t* out) {
    // Support frame 0 and 1 (we have 2 DTCs with freeze frames)
    if (frame_num > 1) {
        return 0;  // No such frame
    }

    // Use stored freeze frame data, NOT current sensor values
    // This is critical - freeze frames are historical snapshots
    const freeze_frame_t& frame = freeze_frame[frame_num];

    // Without a stored frame only PID 00 and PID 02 are answered
    if (!frame.data_stored && pid != PID_SUPPORTED && pid != FREEZE_DTC) {
        return 0;
    }

    uint8_t len = 0;
    out[len++] = pid;
    out[len++] = frame_num;

    switch(pid)
    {
        case PID_SUPPORTED:  // 0x00 - Supported PIDs in freeze frames
            // The PIDs this handler answers: 02, 05, 0C, 0D, 10, 11, 14
            out[len++] = 0x48;  // PIDs 02, 05
            out[len++] = 0x19;  // PIDs 0C, 0D, 10
            out[len++] = 0x90;  // PIDs 11, 14
            out[len++] = 0x00;
            break;

        case FREEZE_DTC:  // 0x02 - DTC that caused this freeze frame to be stored
            {
                // 0x0000 tells the scan tool that no freeze frame is stored
                unsigned int dtc_code = frame.data_stored ? frame.dtc_code : 0x0000;
                out[len++] = (dtc_code & 0xff00) >> 8;
                out[len++] = dtc_code & 0x00ff;
            }
            break;

        case ENGINE_RPM:  // 0x0C - Engine RPM at time of DTC
            // Format: 2 bytes, formula = (A*256 + B) / 4
            out[len++] = (frame.engine_rpm & 0xff00) >> 8;
            out[len++] = frame.engine_rpm & 0x00ff;
            break;

        case ENGINE_COOLANT_TEMP:  // 0x05 - Coolant temperature at time of DTC
            // Format: 1 byte, formula = A - 40 (degrees Celsius)
            out[len++] = frame.coolant_temp;
            break;

        case VEHICLE_SPEED:  // 0x0D - Vehicle speed at time of DTC
            // Format: 1 byte, formula = A (km/h)
            out[len++] = frame.vehicle_speed;
            break;

        case MAF_SENSOR:  // 0x10 - Mass airflow at time of DTC
            // Format: 2 bytes, formula = (A*256 + B) / 100 (grams/sec)
            out[len++] = (frame.maf_airflow & 0xff00) >> 8;
            out[len++] = frame.maf_airflow & 0x00ff;
            break;

        case O2_VOLTAGE:  // 0x14 - O2 sensor voltage at time of DTC
            // Format: 2 bytes, the layout of Mode 01 PID 14
            // A = voltage (0-255), formula = A * 0.005 volts
            // B = short term fuel trim, 0xFF = this sensor is not used for trim
            // The stored value is the 16-bit reading of the O2 pot: its high
            // byte is the voltage byte (full scale = 1.275 V)
            out[len++] = (frame.o2_voltage & 0xff00) >> 8;
            out[len++] = 0xFF;
            break;

        case THROTTLE:  // 0x11 - Throttle position at time of DTC
            // Format: 1 byte, formula = A * 100 / 255 (percent)
            out[len++] = frame.throttle_position;
            break;

        default:
            return 0;  // PID not supported in freeze frames
    }

    return len;
}

/*
 * Mode 02 Handler - Freeze Frame Data
 *
 * Retrieves stored freeze frame data captured when a DTC was set.
 * Unlike Mode 01 which returns current/live data, Mode 02 returns
 * historical snapshots from the moment an emissions fault occurred.
 *
 * Request Format (SAE J1979 service 02 on CAN): one to three pairs
 *   buf[0] = Number of data bytes
 *   buf[1] = MODE2 (0x02)
 *   buf[2] = PID requested
 *   buf[3] = Frame number (taken as 0x00 when the request ends before it)
 *   buf[4], buf[5] and buf[6], buf[7] = second and third pair
 *
 * Response: one message, 0x42 and then PID, frame number and data of every
 * pair that has an answer, in the order of the request. Up to 7 bytes go out
 * as a single frame, more as an ISO-TP multi-frame message.
 *
 * What is answered:
 *   PID 00 (supported PIDs) and PID 02 (DTC that stored the frame) always,
 *   PID 02 with DTC 0x0000 while no frame is stored.
 *   The data PIDs only while a frame is stored.
 *   Anything else (unknown PID, frame number above 1) is left out. When
 *   nothing is left there is no response, so the scan tool times out and
 *   shows NO DATA.
 */
bool handle_mode_02(CAN_message_t& can_MsgRx, CAN_message_t& can_MsgTx, ecu_simClass* ecu_sim) {
    // Check if this is a Mode 02 request
    if (can_MsgRx.buf[1] != MODE2) {
        return false;  // Not our mode, let other handlers try
    }

    uint8_t request_len = can_MsgRx.buf[0];  // At most 7: ecu_sim.cpp update() checks the frame
    uint8_t msg[MODE_02_MSG_SIZE];
    uint8_t len = 0;
    msg[len++] = MODE2_RESPONSE;

    for (uint8_t i = 2; i <= request_len; i += 2) {
        uint8_t frame_num = (i < request_len) ? can_MsgRx.buf[i + 1] : 0x00;
        len += mode_02_answer_pair(can_MsgRx.buf[i], frame_num, &msg[len]);
    }

    if (len > 1) {
        ecu_sim->send_response(msg, len, PID_REPLY_ENGINE);
    }
    // len == 1: no PID in the request, or none with an answer - no response

    return true;  // Mode 02 handled the request
}

// Register Mode 02 handler at compile time
// This automatic registration makes the mode available to the ECU simulator
static ModeRegistrar mode_02_registrar(MODE2, handle_mode_02, "Freeze Frame Data");
