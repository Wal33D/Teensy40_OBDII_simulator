# Changelog

## Unreleased

Checked with the host tests (`make test`); not yet run on a Teensy.

- **Readiness**: Mode 01 PID 01 reports the catalyst, EVAP, O2 sensor, O2 heater and EGR monitors (`41 01 00 07 E5 00`); PID 41 agrees with it (`41 41 00 05 E4 24`)
- **Mode 04** also resets readiness (PID 01, 41), warm-ups (PID 30), distance since clear (PID 31) and the Mode 06 results until the board is powered off and on
- **Mode 07** (pending DTCs), **Mode 0A** (permanent DTCs, kept through Mode 04) and **Mode 06** (monitor test results, six monitor IDs) added
- **Physical addressing**: a request on 7E0, 7E1 or 7E3 is answered only by that ECU; a service it does not have gets `7F <service> 11`
- **Transmission ECU** (7E9) answers the PIDs its bitmap claims (04, 05) and no longer answers `01 20` and `01 40`, which that bitmap does not announce; freeze frame PID 14 is one voltage byte + `FF`
- **VIN** (`09 02`) is reported by the ECM only: the TCM and the FPCM no longer announce InfoType 02 (`09 00` bitmap `14 40 00 00`, was `54 40 00 00`) and no longer send it on 7E1 / 7E3
- **VIN**: the simulator sends an invented VIN, `4JGDA5HB5JB000000`: serial 000000 with a valid check digit; the code and the guides show the same value
- **In-use counters** (`09 08`): the secondary air pair is `00 00 00 00` (was 45,568 completions over 0 conditions); Mode 01 PID 01 and PID 41 report no secondary air monitor and Mode 06 has no results for one
- **Driving simulation**: speed stops at 0 while braking (it wrapped to 254/255 km/h)
- **ISO-TP**: one transfer per ECU, so the three ECUs start their multi-frame answers together; flow control "wait" and "overflow" handled
- **Request frames**: only a valid single frame (length 1 to 7, all of it inside the frame, 11-bit id, not remote) is a request; length 0, reserved PCI types, flow control on 7DF and frames that are too short are ignored (they could clear the codes)
- **Requests without a PID** (length 1) in Modes 01, 02 and 09 get no answer; the padding was read as the PID
- **ISO-TP**: a frame that an ECU ignores (malformed, or on 7DF a service it does not have, such as TesterPresent) no longer stops its running multi-frame answer
- **Requests an ECU stays silent on** (a PID or InfoType it does not have, or none) no longer end the answer it was still sending or had waiting: `01 0C` right after `01 00` on 7DF lost the 7E9 answer
- **Multi-frame requests** are refused with flow control "overflow" (`32`) on 7E0, 7E1 and 7E3 and ignored on 7DF; they got "continue" (`30 00 0A`) and were then dropped
- **ISO-TP**: reserved STmin values (80 to F0, FA to FF) wait 127 ms as ISO 15765-2 says (they waited up to 255 ms), and STmin 01 to 7F is counted from the end of a frame, not from its start
- **Receiving**: only 7DF and 7E0 to 7E7 are let in, through the CAN controller's FIFO (6 frames, in order); any id could fill the 4 mailboxes used before, so a request or flow control could be lost on a busy bus
- **Several ECUs answering** (`01 00`, `01 04`, `01 05`, `09 00`, `09 06` on 7DF) no longer hold up the main loop for 5 to 30 ms; the answers are still 5 ms apart, and an ECU asked on its own id answers at once
- **Mode 02** answers up to three PID / frame number pairs of one request in one message; it answered only the first
- **Freeze frames** hold the values Mode 01 was sending when SW1 was pressed; they held the potentiometer inputs, which Mode 01 does not use (an open input gave 16,383 RPM and 215 C). The potentiometers are no longer read
- **Mode 01 PID 56 and 58** are named long term secondary O2 trim (they were called short term, which is 55 and 57); the bytes sent are the same
- **Mode 09 InfoType 14** is named distance since the EVAP monitoring decision (it was called auxiliary I/O status, with an invented bit table); the bytes sent are the same
- **Wiring**: the README connects the MCP2562 to 5 V (VDD), 3.3 V (VIO) and GND (STBY); it showed 3.3 V as the supply, below the chip's 4.5 V minimum
- **Docs**: README and mode guides corrected to match the code (DTC codes, LED pins, driving states, usage warning, how to add a mode, what clears the freeze frames, PID count, where the values come from)

## Changes from Original Fork

### Original Implementation (skpang.co.uk)
The original simulator had:
- **Mode 01**: Only 8 PIDs (RPM, Speed, Coolant, MAF, O2, Throttle, PID Support, Monitor Status)
- **Mode 03**: Request trouble codes
- **Mode 04**: Clear trouble codes and MIL
- Potentiometer-based value reading (static values)
- Basic CAN communication
- ~200 lines of code

### Our Enhancements

#### Mode 01 - Complete Overhaul
**Original**: 8 basic PIDs
**Now**: 44 PIDs with real Mercedes-Benz data

Added 36 new PIDs:
- All fuel trim PIDs (0x06-0x09)
- Intake pressure (0x0B)
- Timing advance (0x0E)
- Intake air temp (0x0F)
- O2 sensors present (0x13)
- Extended O2 sensors (0x15, 0x19)
- OBD standards (0x1C)
- Engine run time (0x1F)
- PIDs 0x20-0x40 support
- Distance with MIL (0x21)
- Fuel rail pressure (0x23)
- EVAP system (0x2E, 0x32)
- Fuel level (0x2F)
- Warm-ups (0x30)
- Distance since cleared (0x31)
- Barometric pressure (0x33)
- Advanced O2 sensors (0x34, 0x38)
- Catalyst temperatures (0x3C, 0x3D)
- PIDs 0x40-0x60 support
- Monitor status cycle (0x41)
- Battery voltage (0x42)
- Absolute load (0x43)
- Commanded equiv ratio (0x44)
- Relative throttle (0x45)
- Ambient air temp (0x46)
- Throttle position B (0x47)
- Accelerator positions (0x49, 0x4A)
- Commanded throttle (0x4C)
- Fuel type (0x51)
- O2 trim banks (0x56, 0x58)

**Replaced static potentiometer reading with dynamic simulation:**
- 5 driving states (IDLE, CITY, ACCELERATING, HIGHWAY, BRAKING)
- Automatic state transitions every 10 seconds
- Realistic value correlations (RPM/Speed/Load/Throttle)
- Smooth value updates every 100ms
- Dynamic MAF that scales with RPM
- Oscillating O2 sensors (0.35-0.45V)

#### Mode 02 - Freeze Frame (NEW)
**Original**: Not implemented
**Now**: Complete freeze frame support
- Captures sensor values when DTC triggered
- Stores 2 freeze frames
- Responds to all Mode 02 PID requests
- Proper frame number handling

#### Mode 09 - Vehicle Information (NEW)
**Original**: Not implemented
**Now**: Full vehicle information mode
- PID 0x00: Supported PIDs (multi-ECU simulation)
- PID 0x02: VIN (4JGDA5HB5JB000000)
- PID 0x04: Calibration ID (2769011200190170)
- PID 0x06: CVN (EB854939)
- PID 0x08: In-Use Performance Tracking
- PID 0x0A: ECU Name (ECM-EngineControl)
- PID 0x14: Distance since the EVAP monitoring decision
- ISO-TP multi-frame protocol implementation
- Flow control handling for long messages

### Technical Improvements
- **Code size**: From 199 lines to 1,085 lines (5.4x growth)
- **Switch cases**: From 8 to 89 (81 new cases)
- **Header additions**: 29 new PID definitions
- **Protocol compliance**: Perfect ISO 15765-4 CAN format
- **Response format**: Proper 41[PID][DATA] structure
- **Data accuracy**: Based on real Mercedes-Benz captures

### Data Source
The fixed values except the VIN, which is invented, come from a real vehicle; RPM, speed, load, throttle, MAF and O2 voltage are simulated:
- **Vehicle**: Mercedes-Benz
- **VIN**: 4JGDA5HB5JB000000
- **Driving conditions**: Idle, City, Highway, Braking
- **Data points**: 7,510+ logged responses

---
**Modified by**: Waleed Judah (Wal33D)
**Email**: aquataze@yahoo.com
**Original by**: skpang.co.uk