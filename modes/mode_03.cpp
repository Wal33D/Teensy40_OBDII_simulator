/*
 * OBD-II Mode 03 - Request Emissions-Related Diagnostic Trouble Codes
 *
 * This mode provides access to stored emissions-related DTCs (Diagnostic Trouble Codes)
 * that have triggered the Malfunction Indicator Lamp (MIL/Check Engine Light).
 *
 * MODE 03 OVERVIEW:
 * - Returns confirmed/matured DTCs only (pending codes: Mode 07)
 * - DTCs are emissions-related codes, mostly powertrain ("P") codes
 * - First byte indicates number of DTCs stored
 * - Each DTC is 2 bytes in standardized format
 *
 * DTC FORMAT:
 * Byte 1 (High byte):
 *   Bits 7-6: Letter of the code (00 = P, 01 = C, 10 = B, 11 = U)
 *   Bits 5-4: First digit of code
 *   Bits 3-0: Second digit of code
 * Byte 2 (Low byte):
 *   Bits 7-4: Third digit of code
 *   Bits 3-0: Fourth digit of code
 *
 * EXAMPLE:
 *   P0100 = 0x01 0x00 (MAF Circuit Malfunction)
 *   P0200 = 0x02 0x00 (Injector Circuit Malfunction)
 *
 * This is an emissions monitoring function required by EPA/CARB for OBD-II compliance.
 */

#include "../mode_registry.h"
#include <FlexCAN_T4.h>

// External CAN bus instance
extern FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> can1;

// External ECU data structures
extern ecu_t ecu;
extern freeze_frame_t freeze_frame[2];

/*
 * Mode 03 Handler - Request Emissions-Related Trouble Codes
 *
 * Returns stored DTCs that have triggered the MIL (Check Engine Light).
 * These are confirmed emissions faults requiring attention.
 *
 * Response format:
 * - No DTCs: buf[0]=0x02, buf[1]=0x43, buf[2]=0x00
 * - With DTCs: buf[0]=length, buf[1]=0x43, buf[2]=count, buf[3-6]=DTC bytes
 */
bool handle_mode_03(CAN_message_t& can_MsgRx, CAN_message_t& can_MsgTx, ecu_simClass* ecu_sim) {
    // Check if this is a Mode 03 request
    if (can_MsgRx.buf[1] != MODE3) {
        return false;  // Not our mode, let other handlers try
    }

    // Per SAE J1979 on CAN (ISO 15765-4) the count byte is the plain number of
    // DTCs in this message. The MIL bit is not sent here; it is bit 7 of
    // Mode 01 PID 01 byte A.
    //   No DTCs:   7E8 02 43 00
    //   Fault set: 7E8 06 43 02 01 00 02 00   (P0100 MAF circuit, P0200 injector circuit)
    // Mode 07 and Mode 0A use the same layout (ecu_simClass::send_dtc_report).
    ecu_sim->send_dtc_report(MODE3_RESPONSE, ecu.dtc != 0);

    return true;  // Mode 03 request handled successfully
}

// Register Mode 03 handler with the mode registry
// This enables automatic dispatch when Mode 03 requests are received
static ModeRegistrar mode_03_registrar(MODE3, handle_mode_03, "Request Emissions DTCs");
