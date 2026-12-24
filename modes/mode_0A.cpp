/*
 * OBD-II Mode 0A - Request Permanent Emissions-Related Diagnostic Trouble Codes
 *
 * A permanent DTC is stored when a confirmed DTC switches the MIL on. A scan
 * tool cannot erase it: Mode 04 clears the confirmed and pending codes, the
 * permanent ones stay until the ECU itself has seen the monitor pass. This
 * stops a fault being hidden by clearing the codes just before an inspection.
 * Required on US vehicles from model year 2010.
 *
 * FORMAT (SAE J1979 on CAN), the same as Mode 03:
 *   No permanent DTCs:  7E8 02 4A 00
 *   Stored:             7E8 06 4A 02 01 00 02 00   (P0100, P0200)
 * The byte after 0x4A is the plain number of DTCs that follow.
 *
 * SIMULATION:
 *   SW1 switches the fault on   -> permanent DTCs stored (with Mode 03 / 07)
 *   Mode 04                     -> Mode 03 / 07 empty, Mode 0A still reports them
 *   SW1 switches the fault off  -> permanent DTCs gone (the monitor passed)
 *   Power off and on            -> gone (the simulator keeps nothing in flash;
 *                                  a real ECU keeps them in non-volatile memory)
 */

#include "../mode_registry.h"
#include <FlexCAN_T4.h>

// External ECU data structures
extern ecu_t ecu;

/*
 * Mode 0A Handler - Request Permanent Trouble Codes
 *
 * Only the engine ECU (0x7E8) answers, as in Mode 03.
 */
bool handle_mode_0A(CAN_message_t& can_MsgRx, CAN_message_t& can_MsgTx, ecu_simClass* ecu_sim) {
    // Check if this is a Mode 0A request
    if (can_MsgRx.buf[1] != MODEA) {
        return false;  // Not our mode, let other handlers try
    }

    ecu_sim->send_dtc_report(MODEA_RESPONSE, ecu.permanent_dtc != 0);

    return true;  // Mode 0A handled the request
}

// Register Mode 0A handler at compile time
static ModeRegistrar mode_0A_registrar(MODEA, handle_mode_0A, "Permanent Emissions DTCs");
