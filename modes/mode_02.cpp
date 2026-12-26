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

/*
 * Mode 02 Handler - Freeze Frame Data
 *
 * Retrieves stored freeze frame data captured when a DTC was set.
 * Unlike Mode 01 which returns current/live data, Mode 02 returns
 * historical snapshots from the moment an emissions fault occurred.
 *
 * Request Format (SAE J1979 service 02 on CAN):
 *   buf[0] = Number of data bytes
 *   buf[1] = MODE2 (0x02)
 *   buf[2] = PID requested
 *   buf[3] = Frame number (taken as 0x00 when the request is too short to carry it)
 *
 * Response Format:
 *   buf[0] = Number of response bytes
 *   buf[1] = MODE2_RESPONSE (0x42)
 *   buf[2] = PID
 *   buf[3] = Frame number (echo of the request)
 *   buf[4+] = Data bytes (from freeze frame storage)
 *
 * Frame Numbers:
 *   0x00 = Freeze frame for first DTC
 *   0x01 = Freeze frame for second DTC
 *
 * This implementation supports 2 freeze frames corresponding to 2 DTCs.
 *
 * What is answered:
 *   PID 00 (supported PIDs) and PID 02 (DTC that stored the frame) always,
 *   PID 02 with DTC 0x0000 while no frame is stored.
 *   The data PIDs only while a frame is stored.
 *   Anything else (unknown PID, frame number above 1): no response, so the
 *   scan tool times out and shows NO DATA.
 */
bool handle_mode_02(CAN_message_t& can_MsgRx, CAN_message_t& can_MsgTx, ecu_simClass* ecu_sim) {
    // Check if this is a Mode 02 request
    if (can_MsgRx.buf[1] != MODE2) {
        return false;  // Not our mode, let other handlers try
    }

    if (can_MsgRx.buf[0] < 2) {
        return true;  // No PID in the request: no response
    }

    uint8_t pid = can_MsgRx.buf[2];

    // Extract frame number from request
    // Standard OBD-II: buf[2]=PID, buf[3]=Frame; a 2-byte request means frame 0x00
    uint8_t frame_num = (can_MsgRx.buf[0] >= 3) ? can_MsgRx.buf[3] : 0x00;

    // Support frame 0 and 1 (we have 2 DTCs with freeze frames)
    if (frame_num > 1) {
        return true;  // No such frame: no response
    }

    // Use stored freeze frame data, NOT current sensor values
    // This is critical - freeze frames are historical snapshots
    bool stored = freeze_frame[frame_num].data_stored;

    // Without a stored frame only PID 00 and PID 02 are answered
    if (!stored && pid != PID_SUPPORTED && pid != FREEZE_DTC) {
        return true;  // No data for this PID: no response
    }

    // Setup response message: 42, PID, frame number, then the data
    can_MsgTx.id = PID_REPLY;
    can_MsgTx.len = 8;
    can_MsgTx.buf[1] = MODE2_RESPONSE;
    can_MsgTx.buf[2] = pid;
    can_MsgTx.buf[3] = frame_num;

    switch(pid)
    {
        case PID_SUPPORTED:  // 0x00 - Supported PIDs in freeze frames
            // The PIDs this handler answers: 02, 05, 0C, 0D, 10, 11, 14
            can_MsgTx.buf[0] = 0x07;
            can_MsgTx.buf[4] = 0x48;  // PIDs 02, 05
            can_MsgTx.buf[5] = 0x19;  // PIDs 0C, 0D, 10
            can_MsgTx.buf[6] = 0x90;  // PIDs 11, 14
            can_MsgTx.buf[7] = 0x00;
            ecu_sim->send_frame(can_MsgTx);
            break;

        case FREEZE_DTC:  // 0x02 - DTC that caused this freeze frame to be stored
            {
                // 0x0000 tells the scan tool that no freeze frame is stored
                unsigned int dtc_code = stored ? freeze_frame[frame_num].dtc_code : 0x0000;
                can_MsgTx.buf[0] = 0x05;
                can_MsgTx.buf[4] = (dtc_code & 0xff00) >> 8;
                can_MsgTx.buf[5] = dtc_code & 0x00ff;
                ecu_sim->send_frame(can_MsgTx);
            }
            break;

        case ENGINE_RPM:  // 0x0C - Engine RPM at time of DTC
            // Format: 2 bytes, formula = (A*256 + B) / 4
            can_MsgTx.buf[0] = 0x05;
            can_MsgTx.buf[4] = (freeze_frame[frame_num].engine_rpm & 0xff00) >> 8;
            can_MsgTx.buf[5] = freeze_frame[frame_num].engine_rpm & 0x00ff;
            ecu_sim->send_frame(can_MsgTx);
            break;

        case ENGINE_COOLANT_TEMP:  // 0x05 - Coolant temperature at time of DTC
            // Format: 1 byte, formula = A - 40 (degrees Celsius)
            can_MsgTx.buf[0] = 0x04;
            can_MsgTx.buf[4] = freeze_frame[frame_num].coolant_temp;
            ecu_sim->send_frame(can_MsgTx);
            break;

        case VEHICLE_SPEED:  // 0x0D - Vehicle speed at time of DTC
            // Format: 1 byte, formula = A (km/h)
            can_MsgTx.buf[0] = 0x04;
            can_MsgTx.buf[4] = freeze_frame[frame_num].vehicle_speed;
            ecu_sim->send_frame(can_MsgTx);
            break;

        case MAF_SENSOR:  // 0x10 - Mass airflow at time of DTC
            // Format: 2 bytes, formula = (A*256 + B) / 100 (grams/sec)
            can_MsgTx.buf[0] = 0x05;
            can_MsgTx.buf[4] = (freeze_frame[frame_num].maf_airflow & 0xff00) >> 8;
            can_MsgTx.buf[5] = freeze_frame[frame_num].maf_airflow & 0x00ff;
            ecu_sim->send_frame(can_MsgTx);
            break;

        case O2_VOLTAGE:  // 0x14 - O2 sensor voltage at time of DTC
            // Format: 2 bytes, the layout of Mode 01 PID 14
            // A = voltage (0-255), formula = A * 0.005 volts
            // B = short term fuel trim, 0xFF = this sensor is not used for trim
            // The stored value is the 16-bit reading of the O2 pot: its high
            // byte is the voltage byte (full scale = 1.275 V)
            can_MsgTx.buf[0] = 0x05;
            can_MsgTx.buf[4] = (freeze_frame[frame_num].o2_voltage & 0xff00) >> 8;
            can_MsgTx.buf[5] = 0xFF;
            ecu_sim->send_frame(can_MsgTx);
            break;

        case THROTTLE:  // 0x11 - Throttle position at time of DTC
            // Format: 1 byte, formula = A * 100 / 255 (percent)
            can_MsgTx.buf[0] = 0x04;
            can_MsgTx.buf[4] = freeze_frame[frame_num].throttle_position;
            ecu_sim->send_frame(can_MsgTx);
            break;

        default:
            // PID not supported in freeze frames: no response
            break;
    }

    return true;  // Mode 02 handled the request
}

// Register Mode 02 handler at compile time
// This automatic registration makes the mode available to the ECU simulator
static ModeRegistrar mode_02_registrar(MODE2, handle_mode_02, "Freeze Frame Data");
