/*
 * OBD-II Mode 06 - Request On-Board Monitoring Test Results
 *
 * Mode 06 gives the numbers behind the readiness bits: for each monitor the
 * last measured value of its tests together with the limits it is judged
 * against. A value outside its limits is a failed test.
 *
 * FORMAT (SAE J1979 on CAN):
 *   Request:   06 <MID>              MID = on-board diagnostic monitor ID
 *   Supported: 46 <MID> <4 bytes>    for MID 00, 20, 40 ... E0: bitmap of the
 *                                    next 32 MIDs, last bit = next range exists
 *   Results:   46 then one group of nine bytes per test:
 *                <MID> <TID> <unit and scaling ID>
 *                <value high> <value low> <min high> <min low> <max high> <max low>
 *   One request may carry up to six "supported" MIDs; test results are asked
 *   for one MID at a time. A group does not fit a single frame, so results
 *   are always an ISO-TP multi-frame message.
 *
 * SIMULATION:
 * Only the engine ECU (0x7E8) has monitors. It reports one MID for each
 * monitor that Mode 01 PID 01 lists as supported (see mode_06_tests below).
 * Every test passes. After Mode 04 no monitor has run yet: value and both
 * limits read 0000 until the board is powered off and on, like the readiness
 * bits.
 *
 * The MID, TID and unit/scaling numbers follow the SAE J1979 appendices as
 * far as known; TIDs 80 and above are manufacturer-defined by the standard.
 */

#include "../mode_registry.h"
#include <FlexCAN_T4.h>

// External ECU data structures
extern ecu_t ecu;

typedef struct {
    uint8_t mid;      // Monitor ID
    uint8_t tid;      // Test ID (01-7F standardized, 80-FE manufacturer-defined)
    uint8_t unit;     // Unit and scaling ID
    uint16_t value;   // Test value
    uint16_t min;     // Minimum test limit
    uint16_t max;     // Maximum test limit
} mode_06_test_t;

// Tests of one MID stay together; MIDs in rising order.
static const mode_06_test_t mode_06_tests[] = {
    // MID 01 - Oxygen sensor monitor, bank 1 sensor 1
    //   TID 01: rich to lean sensor threshold voltage, a constant (value = min = max)
    //           unit 0A = 0.122 mV per bit: 0x0BB0 = 0.365 V
    //   TID 05: rich to lean sensor switch time
    //           unit 10 = 1 ms per bit: 72 ms, limit 0 to 100 ms
    { 0x01, 0x01, 0x0A, 0x0BB0, 0x0BB0, 0x0BB0 },
    { 0x01, 0x05, 0x10, 0x0048, 0x0000, 0x0064 },

    // MID 21 - Catalyst monitor, bank 1
    //   TID 80: oxygen storage, rear to front sensor ratio
    //           unit 20 = ratio, 0.0039062 per bit: 0.19, limit 0 to 0.50
    { 0x21, 0x80, 0x20, 0x0030, 0x0000, 0x0080 },

    // MID 31 - EGR monitor, bank 1
    //   TID 81: flow test, unit 01 = raw value, 1 per bit
    { 0x31, 0x81, 0x01, 0x0096, 0x0050, 0x00FF },

    // MID 3C - EVAP monitor, 0.020" leak
    //   TID 82: leak test, unit 01 = raw value, 1 per bit
    { 0x3C, 0x82, 0x01, 0x0012, 0x0000, 0x0040 },

    // MID 41 - Oxygen sensor heater monitor, bank 1 sensor 1
    //   TID 83: heater test, unit 01 = raw value, 1 per bit
    { 0x41, 0x83, 0x01, 0x0064, 0x0032, 0x00C8 },

    // MID A1 - Misfire monitor, general data
    //   TID 0B: average misfire counts of the last ten driving cycles
    //   TID 0C: misfire counts of the last/current driving cycle
    //           unit 24 = counts, 1 per bit: no misfires, limit 0 to 65535
    { 0xA1, 0x0B, 0x24, 0x0000, 0x0000, 0xFFFF },
    { 0xA1, 0x0C, 0x24, 0x0000, 0x0000, 0xFFFF },
};
#define MODE_06_TEST_COUNT (sizeof(mode_06_tests) / sizeof(mode_06_tests[0]))

// The longest answer: 0x46 + six bitmaps of 5 bytes, or 0x46 + all tests of one MID
#define MODE_06_MSG_SIZE 64

// Highest MID with test results
static uint8_t mode_06_last_mid(void) {
    return mode_06_tests[MODE_06_TEST_COUNT - 1].mid;
}

// True when `mid` is a "supported MIDs" request (00, 20, 40 ... E0)
static bool mode_06_is_bitmap_mid(uint8_t mid) {
    return (mid & 0x1F) == 0;
}

/*
 * Bitmap of the 32 MIDs after `base`: bit 7 of the first byte = base + 1,
 * bit 0 of the last byte = base + 0x20 (the next "supported MIDs" request).
 * Returns false when this ECU does not answer `base`: the range starts
 * above the last MID with test results.
 */
static bool mode_06_bitmap(uint8_t base, uint8_t* out) {
    if (base > mode_06_last_mid()) {
        return false;
    }

    out[0] = out[1] = out[2] = out[3] = 0x00;
    for (uint8_t i = 0; i < MODE_06_TEST_COUNT; i++) {
        uint8_t mid = mode_06_tests[i].mid;
        if (mid > base && mid <= base + 0x20) {
            uint8_t offset = mid - base - 1;
            out[offset / 8] |= 0x80 >> (offset % 8);
        }
    }
    if (base < 0xE0 && mode_06_last_mid() > base + 0x20) {
        out[3] |= 0x01;  // More MIDs above: the next bitmap is supported
    }
    return true;
}

/*
 * Mode 06 Handler - On-Board Monitoring Test Results
 */
bool handle_mode_06(CAN_message_t& can_MsgRx, CAN_message_t& can_MsgTx, ecu_simClass* ecu_sim) {
    // Check if this is a Mode 06 request
    if (can_MsgRx.buf[1] != MODE6) {
        return false;  // Not our mode, let other handlers try
    }

    uint8_t request_len = can_MsgRx.buf[0];  // Mode byte + one byte per MID
    if (request_len < 2 || request_len > 7) {
        return true;  // No MID in the request, or not a single frame: no response
    }

    uint8_t msg[MODE_06_MSG_SIZE];
    uint8_t len = 0;
    msg[len++] = MODE6_RESPONSE;

    if (mode_06_is_bitmap_mid(can_MsgRx.buf[2])) {
        // Supported MIDs: one to six of them, and nothing else, in one request
        for (uint8_t i = 2; i <= request_len; i++) {
            if (!mode_06_is_bitmap_mid(can_MsgRx.buf[i])) {
                return true;  // Mixed request: no response
            }
        }
        for (uint8_t i = 2; i <= request_len; i++) {
            uint8_t bitmap[4];
            if (mode_06_bitmap(can_MsgRx.buf[i], bitmap)) {
                msg[len++] = can_MsgRx.buf[i];
                msg[len++] = bitmap[0];
                msg[len++] = bitmap[1];
                msg[len++] = bitmap[2];
                msg[len++] = bitmap[3];
            }
        }
    } else {
        // Test results: exactly one MID
        if (request_len != 2) {
            return true;  // No response
        }
        for (uint8_t i = 0; i < MODE_06_TEST_COUNT && len + 9 <= MODE_06_MSG_SIZE; i++) {
            const mode_06_test_t& test = mode_06_tests[i];
            if (test.mid != can_MsgRx.buf[2]) {
                continue;
            }
            // After Mode 04 the monitor has not run yet: everything reads 0
            uint16_t value = ecu.cleared ? 0 : test.value;
            uint16_t min = ecu.cleared ? 0 : test.min;
            uint16_t max = ecu.cleared ? 0 : test.max;
            msg[len++] = test.mid;
            msg[len++] = test.tid;
            msg[len++] = test.unit;
            msg[len++] = (value >> 8) & 0xFF;
            msg[len++] = value & 0xFF;
            msg[len++] = (min >> 8) & 0xFF;
            msg[len++] = min & 0xFF;
            msg[len++] = (max >> 8) & 0xFF;
            msg[len++] = max & 0xFF;
        }
    }

    if (len > 1) {
        ecu_sim->send_response(msg, len, PID_REPLY_ENGINE);
    }
    // len == 1: MID not supported - no response (the scan tool times out)

    return true;  // Mode 06 handled the request
}

// Register Mode 06 handler at compile time
static ModeRegistrar mode_06_registrar(MODE6, handle_mode_06, "On-Board Monitoring Test Results");
