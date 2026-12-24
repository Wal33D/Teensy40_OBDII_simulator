/*
 * OBD-II Mode 07 - Request Pending Emissions-Related Diagnostic Trouble Codes
 *
 * Pending DTCs are faults detected during the current or the last completed
 * driving cycle, reported before (and while) they are confirmed in Mode 03.
 * A scan tool reads them after a repair and a clear to see whether the fault
 * comes back without waiting for the MIL.
 *
 * FORMAT (SAE J1979 on CAN), the same as Mode 03:
 *   No pending DTCs:  7E8 02 47 00
 *   Fault set:        7E8 06 47 02 01 00 02 00   (P0100, P0200)
 * The byte after 0x47 is the plain number of DTCs that follow.
 *
 * SIMULATION:
 * The simulator has one fault, switched on and off with SW1. While it is on,
 * its two DTCs are confirmed (Mode 03) and pending (Mode 07) at the same time,
 * like a fault that failed again in the current driving cycle. Mode 04 clears
 * both. There is no "pending only" state.
 */

#include "../mode_registry.h"
#include <FlexCAN_T4.h>

// External ECU data structures
extern ecu_t ecu;

/*
 * Mode 07 Handler - Request Pending Trouble Codes
 *
 * Only the engine ECU (0x7E8) answers, as in Mode 03.
 */
bool handle_mode_07(CAN_message_t& can_MsgRx, CAN_message_t& can_MsgTx, ecu_simClass* ecu_sim) {
    // Check if this is a Mode 07 request
    if (can_MsgRx.buf[1] != MODE7) {
        return false;  // Not our mode, let other handlers try
    }

    ecu_sim->send_dtc_report(MODE7_RESPONSE, ecu.dtc != 0);

    return true;  // Mode 07 handled the request
}

// Register Mode 07 handler at compile time
static ModeRegistrar mode_07_registrar(MODE7, handle_mode_07, "Pending Emissions DTCs");
