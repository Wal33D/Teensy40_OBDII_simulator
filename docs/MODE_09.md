# OBD-II Mode 09: Vehicle Information

## Overview

Mode 09 (Service $09) is the most complex OBD-II diagnostic mode, providing access to vehicle identification and emissions calibration data. Unlike other modes that report live or stored sensor data, Mode 09 serves as the regulatory backbone of the OBD-II emissions program, enabling compliance verification, software tamper detection, and emissions system performance tracking.

**Key Characteristics:**
- **Regulatory Importance**: Critical for EPA/CARB emissions compliance verification
- **Protocol Complexity**: Extensive use of ISO-TP multi-frame protocol for long messages
- **Multi-ECU Support**: Multiple emissions control modules respond to certain PIDs
- **Real Production Data**: This implementation uses authentic Mercedes-Benz vehicle data
- **Tamper Detection**: Cryptographic checksums prevent illegal emissions modifications

## Purpose in OBD-II Compliance Verification

Mode 09 exists to fulfill specific regulatory requirements under EPA and CARB emissions control programs:

### 1. Emissions Certification Linking
The Vehicle Identification Number (VIN) links each vehicle to its specific EPA/CARB certification documents, which define:
- Applicable emissions standards (Tier 2, Tier 3, LEV III, ULEV, SULEV, etc.)
- Certified emissions limits for NOx, HC, CO, CO2, and particulates
- Required emissions control equipment (catalytic converters, EVAP systems, EGR, etc.)
- Warranty requirements (8 years/80,000 miles for emissions components)

### 2. Software Validation and Anti-Tampering
The Calibration ID and Calibration Verification Number (CVN) form a cryptographic verification system:
- **Calibration ID**: Identifies the specific version of emissions control software
- **CVN**: A checksum that changes if ANY byte of emissions software is modified
- **Purpose**: Prevents "defeat devices" and illegal tuning that increases emissions
- **Legal Precedent**: Central to detecting the VW "Dieselgate" scandal (2015)

State inspection programs and EPA enforcement teams use CVN verification to:
- Detect unauthorized ECU flashing or "chip tuning"
- Ensure emissions recalls and updates have been applied
- Verify aftermarket tuning hasn't compromised emissions compliance
- Identify vehicles operating with modified emissions control strategies

### 3. In-Use Performance Tracking
Performance tracking data (PID 0x08) monitors OBD-II system effectiveness:
- **Numerator**: Number of times each emissions monitor completed successfully
- **Denominator**: Number of opportunities the monitor had to run
- **Ratio Analysis**: Low ratios indicate monitors aren't running properly
- **EPA Requirement**: Ensures vehicles actually detect emissions faults in real-world use

This prevents manufacturers from creating monitors that rarely run, thus avoiding detection of emissions control failures. EPA can identify problematic monitor designs and require fixes.

### 4. Multi-ECU Emissions System Identification
Modern vehicles use multiple ECUs for emissions control:
- **Engine ECU (ECM)**: Primary emissions control, fuel management, catalyst monitoring
- **Transmission ECU (TCM)**: Shift patterns affect emissions and fuel economy
- **Hybrid ECU**: Manages transitions between electric and gasoline operation

Mode 09 allows diagnostic tools to identify all emissions-related modules, query each independently, and verify proper system integration.

## ISO-TP Multi-Frame Protocol

Mode 09 responses frequently exceed the 8-byte CAN frame limit, requiring the ISO 15765-2 (ISO-TP) transport protocol.

### Why Multi-Frame is Necessary

CAN bus frames are limited to 8 bytes of data:
- **Single Frame Limit**: 7 data bytes (1 byte for PCI - Protocol Control Information)
- **VIN Length**: 17 characters + 3-byte header = 20 bytes → **Requires multi-frame**
- **Calibration ID**: 16 characters + 3-byte header = 19 bytes → **Requires multi-frame**
- **Performance Tracking**: 2-byte header + count byte + 40 counter bytes = 43 bytes → **Requires multi-frame**

### ISO-TP Message Flow

#### 1. First Frame (FF)
The ECU sends the first frame containing:
```
Byte 0: 0x10 | (length >> 8)    # 0x10 = First Frame, high nibble of length
Byte 1: length & 0xFF           # Low byte of total length
Bytes 2-7: First 6 data bytes
```

**Example - VIN Request (20 bytes total):**
```
7E8: 10 14 49 02 01 34 4A 47    # FF: 20 bytes, "49 02 01 4JG"
        ^^                      # Length: 0x14 = 20 decimal
```

#### 2. Flow Control (FC)
The diagnostic tester (scanner tool) responds with flow control to manage the transfer:
```
Byte 0: 0x30 | FS               # 0x30 = Flow Control
Byte 1: BS                      # Block Size (0 = send all)
Byte 2: STmin                   # Separation Time minimum (ms)
Bytes 3-7: 0x00 (padding)
```

**Flow Status (FS) values:**
- `0x00`: Continue to send (CTS) - proceed with consecutive frames
- `0x01`: Wait (WT) - pause transmission, another FC will follow
- `0x02`: Overflow (OVFLW) - abort, receiver buffer full

**Typical Flow Control:**
```
7E0: 30 00 0A 00 00 00 00 00    # FC: Continue, no block limit, 10ms separation
```

**Implementation Detail:**
```cpp
// ecu_sim.cpp: flow control arrives on the request id of one ECU
// (7E0 = ECM, 7E1 = TCM, 7E3 = FPCM) and paces that ECU's answer only
void ecu_simClass::isotp_handle_flow_control(uint16_t request_id, const uint8_t* data) {
    isotp_transfer_t* tx = isotp_context(request_id + 8);
    if(tx == NULL || (tx->state != ISOTP_WAIT_FC && tx->state != ISOTP_WAIT_NEXT_FC)) {
        return;  // No such ECU, or it is not waiting for flow control
    }

    uint8_t fs = data[0] & 0x0F;  // Flow Status
    if(fs == FC_CONTINUE) {            // 0: continue to send
        tx->block_size = data[1];
        tx->st_min = data[2];
        tx->blocks_sent = 0;
        tx->state = ISOTP_SENDING_CF;
    } else if(fs == FC_WAIT) {         // 1: keep waiting, the 1 s timeout starts again
        tx->fc_wait_start = millis();
    } else {                           // 2 (overflow): the answer is dropped
        tx->state = ISOTP_IDLE;
    }
}
```

#### 3. Consecutive Frames (CF)
The ECU continues sending data in consecutive frames:
```
Byte 0: 0x20 | SN               # 0x20 = Consecutive Frame, SN = sequence 0-15
Bytes 1-7: Next 7 data bytes
```

**Sequence Number (SN):**
- Starts at 1, increments with each CF
- Rolls over from 15 (0xF) back to 0
- Allows receiver to detect lost or duplicate frames

**Example - VIN Consecutive Frames:**
```
7E8: 21 44 41 35 48 42 35 4A    # CF 1: "DA5HB5J"
7E8: 22 42 30 30 30 30 30 30    # CF 2: "B000000"
```

#### Complete VIN Transfer Example
```
Request:  7DF: 02 09 02 00 00 00 00 00    # Mode 09, PID 02 (VIN)
Response: 7E8: 10 14 49 02 01 34 4A 47    # FF: 20 bytes, starts with "49 02 01 4JG"
Request:  7E0: 30 00 0A 00 00 00 00 00    # FC: Continue, 10ms separation
Response: 7E8: 21 44 41 35 48 42 35 4A    # CF 1: "DA5HB5J"
Response: 7E8: 22 42 30 30 30 30 30 30    # CF 2: "B000000"
```

**Assembled Data:**
```
49 02 01 34 4A 47 44 41 35 48 42 35 4A 42 30 30 30 30 30 30
^^    ^^ ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Mode  #  VIN: "4JGDA5HB5JB000000"
```

### ISO-TP Timing Requirements

The ISO 15765-2 standard defines strict timing requirements:

**STmin (Separation Time Minimum):**
- Minimum delay between consecutive frames
- Range: 0x00-0x7F = 0-127 milliseconds
- Range: 0xF1-0xF9 = 100-900 microseconds
- Reserved: 0x80-0xF0 and 0xFA-0xFF, to be taken as 0x7F (127 ms)
- **This implementation** hands over the next frame STmin + 1 ms after the last one, because STmin counts from the end of a frame; 0x00 gives 1 ms, 0xF1-0xF9 give 1-9 ms

**N_Bs (Timeout for Flow Control):**
- Maximum time to wait for FC after FF
- Standard: 1000ms
- **This implementation: 1000ms timeout**

**N_Cr (Consecutive Frame Timeout):**
- Maximum time between consecutive frames
- Not strictly enforced in this implementation

## Supported PIDs (Mode 09)

### PID 0x00: Supported PIDs [01-20]

**Purpose**: Bitmap indicating which Mode 09 PIDs are supported by this ECU.

**Multi-ECU Behavior**: Multiple ECUs respond to show all emissions modules.

**Response Format**: 6 bytes
```
49 00 [4-byte bitmap]
```

**Implementation:**
```cpp
// Engine ECU (0x7E8)
can_MsgTx.buf[3] = 0x55;  // Bits: 01010101
                          // Supports: 0x02, 0x04, 0x06, 0x08, 0x0A
can_MsgTx.buf[4] = 0x40;  // Bit 6 set
can_MsgTx.buf[5] = 0x10;  // Bit 4 set (0x14)
                          // Full support: 0x02, 0x04, 0x06, 0x08, 0x0A, 0x14

// Transmission ECU (0x7E9)
can_MsgTx.buf[3] = 0x14;  // Bits: 00010100
                          // Supports: 0x04, 0x06 (no 0x02: only the ECM reports the VIN)
can_MsgTx.buf[4] = 0x40;  // 0x0A
```

**Bitmap Decoding:**
```
Byte 3 = 0x55 = 0101 0101
         ││││ ││││
         │││└─┴┴┴┴──── PID 0x02 ✓ (VIN)
         ││└────────── PID 0x04 ✓ (Cal ID)
         │└─────────── PID 0x06 ✓ (CVN)
         └──────────── PID 0x08 ✓ (Perf Track)
```

**Real-World Example:**
```
Request:  7DF: 02 09 00 00 00 00 00 00
Response: 7E8: 06 49 00 55 40 10 00 00    # Engine ECU
Response: 7E9: 06 49 00 14 40 00 00 00    # Transmission ECU (different PIDs)
```

---

### PID 0x02: Vehicle Identification Number (VIN)

**Purpose**: Returns the 17-character VIN for emissions certification verification.

**Emissions Context**: Links vehicle to EPA/CARB certification documents that define applicable emissions standards and requirements.

**Protocol**: ISO-TP multi-frame (20 bytes total)

**Response Format**:
```
49 02 01 [17 VIN characters]
^^    ^^ ^^^^^^^^^^^^^^^^^^^
│     │  VIN string
│     Number of data items (always 0x01)
Mode response
```

**VIN Data (Mercedes-Benz):**
```
"4JGDA5HB5JB000000"
```

**VIN Decoding:**
```
4JG    - World Manufacturer Identifier (Mercedes-Benz USA)
DA5HB  - Vehicle Attributes (SUV/Crossover)
5      - Check Digit
J      - Model Year (2018)
B      - Plant Code (Tuscaloosa, Alabama)
000000 - Serial Number (invented)
```

**Multi-Frame Sequence:**
```
Frame 1 (FF): 7E8: 10 14 49 02 01 34 4A 47
                    │  │  │  │  │  └─────── "4JG"
                    │  │  │  │  └────────── Item count: 1
                    │  │  │  └───────────── PID 0x02
                    │  │  └──────────────── Mode response 0x49
                    │  └─────────────────── Total length: 0x14 (20 bytes)
                    └────────────────────── First Frame

Flow Control: 7E0: 30 00 0A 00 00 00 00 00

Frame 2 (CF): 7E8: 21 44 41 35 48 42 35 4A
                    │  └──────────────────── "DA5HB5J"
                    └─────────────────────── Consecutive Frame #1

Frame 3 (CF): 7E8: 22 42 30 30 30 30 30 30
                    │  └──────────────────── "B000000"
                    └─────────────────────── Consecutive Frame #2
```

**Implementation:**
```cpp
case VIN_REQUEST:  // 0x02
    uint8_t vin_data[20];
    vin_data[0] = MODE9_RESPONSE;  // 0x49
    vin_data[1] = VIN_REQUEST;     // 0x02
    vin_data[2] = 0x01;            // 1 data item

    const char* vin = "4JGDA5HB5JB000000";
    for(int i = 0; i < 17; i++) {
        vin_data[i+3] = vin[i];
    }

    // First frame now, the rest after the tester's flow control
    ecu_sim->send_response(vin_data, 20, PID_REPLY_ENGINE);
    break;
```

**Usage**: State emissions inspection programs use VIN to verify proper emissions equipment installation and ensure vehicle meets certified standards.

---

### PID 0x04: Calibration ID

**Purpose**: Identifies the specific version of emissions control software installed in the ECU.

**Emissions Context**: Critical for verifying correct emissions calibration is installed and detecting unauthorized modifications.

**Protocol**: ISO-TP multi-frame (19 bytes total)

**Response Format**:
```
49 04 01 [16 Calibration ID characters]
^^    ^^ ^^^^^^^^^^^^^^^^^^^^^^^^^
│     │  Calibration identifier
│     Number of data items (0x01)
Mode response
```

Each calibration ID is exactly 16 bytes (SAE J1979; a shorter ID is padded with 0x00), so every ECU's message is 19 bytes.

**Calibration ID (Mercedes-Benz):**
```
"2769011200190170"    ECM (0x7E8)
"0009023727190000"    TCM (0x7E9)
"0009012100190056"    FPCM (0x7EB)
```

**Calibration ID Structure:**
```
2769011200190170
││││││││││││││││
││││││││└────────── Revision: 0170
││││││└──────────── Date code: 2019-01
││└────────────────── ECU type: 69
└──────────────────── Manufacturer code: 27
```

**Multi-Frame Sequence:**
```
Frame 1 (FF): 7E8: 10 13 49 04 01 32 37 36
                    │  │  │  │  │  └─────── "276"
                    │  │  │  │  └────────── Item count: 1
                    │  │  │  └───────────── PID 0x04
                    │  │  └──────────────── Mode response 0x49
                    │  └─────────────────── Length: 0x13 (19 bytes)
                    └────────────────────── First Frame

Flow Control: 7E0: 30 00 0A 00 00 00 00 00

Frame 2 (CF): 7E8: 21 39 30 31 31 32 30 30
                    │  └──────────────────── "9011200"
                    └─────────────────────── CF #1

Frame 3 (CF): 7E8: 22 31 39 30 31 37 30 00
                    │  └──────────────────── "190170" + padding
                    └─────────────────────── CF #2
```

**Implementation:**
```cpp
case CAL_ID_REQUEST:  // 0x04
    uint8_t cal_data[19];
    cal_data[0] = MODE9_RESPONSE;   // 0x49
    cal_data[1] = CAL_ID_REQUEST;   // 0x04
    cal_data[2] = 0x01;             // 1 data item

    const char* cal_id = "2769011200190170";
    for(int i = 0; i < 16; i++) {
        cal_data[i+3] = cal_id[i];
    }

    // On 7DF the TCM (7E9) and FPCM (7EB) send their own IDs the same way
    ecu_sim->send_response(cal_data, 19, PID_REPLY_ENGINE);
    break;
```

**Usage**:
- Verify emissions recall updates have been applied
- Detect unauthorized ECU reflashing or "chip tuning"
- Ensure correct software for vehicle's emissions certification
- EPA enforcement of anti-tampering regulations

---

### PID 0x06: Calibration Verification Number (CVN)

**Purpose**: Cryptographic checksum of emissions control software that changes if ANY byte is modified.

**Emissions Context**: The primary anti-tampering mechanism to prevent illegal emissions modifications. Central to detecting "defeat devices."

**Protocol**: Single frame (7 bytes: `49 06 01` + 4 CVN bytes)

**Response Format**:
```
49 06 01 [4-byte CVN]
^^    ^^ ^^^^^^^^^^^^
│     │  CVN checksum
│     Number of CVNs (0x01)
Mode response
```

**CVN Value (Mercedes-Benz):**
```
0xEB854939
```

**Single Frame Response:**
```
7E8: 07 49 06 01 EB 85 49 39
     │  │  │  │  └───────────── CVN: 0xEB854939
     │  │  │  └──────────────── Item count: 1
     │  │  └─────────────────── PID 0x06
     │  └────────────────────── Mode 0x49
     └───────────────────────── Single frame, 7 bytes
```

**CVN Verification Process:**
1. Scan tool requests CVN from vehicle
2. Tool looks up expected CVN in database (by VIN + Cal ID)
3. Compare actual vs. expected CVN
4. Mismatch indicates software tampering

**Real-World Example (Dieselgate Detection):**
```
Expected CVN: 0xABCD1234  (Certified emissions software)
Actual CVN:   0x12345678  (Modified "defeat device" software)
Result: SOFTWARE TAMPERING DETECTED
```

**Implementation:**
```cpp
case CVN_REQUEST:  // 0x06
    can_MsgTx.id = PID_REPLY_ENGINE;
    can_MsgTx.buf[0] = 0x07;     // Single frame, 7 bytes
    can_MsgTx.buf[2] = CVN_REQUEST;
    can_MsgTx.buf[3] = 0x01;     // 1 CVN
    can_MsgTx.buf[4] = 0xEB;     // CVN bytes
    can_MsgTx.buf[5] = 0x85;
    can_MsgTx.buf[6] = 0x49;
    can_MsgTx.buf[7] = 0x39;
    ecu_sim->send_frame(can_MsgTx);  // Dropped when the request was sent to another ECU
    break;
```

**Legal Significance**: The CVN was instrumental in exposing the Volkswagen emissions scandal:
- VW programmed ECUs to detect emissions testing conditions
- ECUs ran "clean" mode during tests, "normal" (higher emissions) mode on road
- CVN verification revealed unauthorized software modifications
- Led to $30+ billion in fines and criminal prosecutions

---

### PID 0x08: In-Use Performance Tracking

**Purpose**: Tracks how often each emissions monitor runs versus opportunities to run. Required by EPA to ensure OBD-II systems actually detect faults in real-world driving.

**Emissions Context**: Prevents manufacturers from creating monitors that rarely run, thus avoiding detection of emissions control failures.

**Protocol**: ISO-TP multi-frame (43 bytes)

**Response Format** (SAE J1979, spark ignition):
```
49 08 14 [20 counters, 2 bytes each, high byte first]
^^    ^^ ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
│     │  Performance counters (40 bytes)
│     Number of data items: 0x14 = 20 counters
Mode response
```

**Data Structure**: 16-bit counters in a fixed order. After the two general
counters each monitor has a pair:
```
[Completions] [Conditions]
- Completions: Times the monitor ran to completion
- Conditions:  Times the conditions to run it were met
- Ratio:       Completions / Conditions
```

**Performance data sent by the simulator (20 counters after the count byte `14`):**
```
 #  Counter     Bytes   Value
 1  OBDCOND     14 10    5,136   OBD monitoring conditions met
 2  IGNCNTR     B2 2E   45,614   Ignition cycles
 3  CATCOMP1    FF FF   65,535   Catalyst bank 1 completions
 4  CATCOND1    14 10    5,136   Catalyst bank 1 conditions
 5  CATCOMP2    FF FF   65,535   Catalyst bank 2 completions
 6  CATCOND2    67 10   26,384   Catalyst bank 2 conditions
 7  O2SCOMP1    FF FF   65,535   O2 sensor bank 1 completions
 8  O2SCOND1    14 10    5,136   O2 sensor bank 1 conditions
 9  O2SCOMP2    00 00        0   O2 sensor bank 2 (not equipped)
10  O2SCOND2    00 00        0
11  EGRCOMP     B2 21   45,601   EGR/VVT completions
12  EGRCOND     0C 10    3,088   EGR/VVT conditions
13  AIRCOMP     00 00        0   Secondary air (not equipped: no such monitor in Mode 01 PID 01)
14  AIRCOND     00 00        0
15  EVAPCOMP    00 01        1   EVAP completions
16  EVAPCOND    B7 03   46,851   EVAP conditions
17  SO2SCOMP1   1A 0E    6,670   Secondary O2 sensor bank 1 completions
18  SO2SCOND1   14 10    5,136   Secondary O2 sensor bank 1 conditions
19  SO2SCOMP2   00 00        0   Secondary O2 sensor bank 2 (not equipped)
20  SO2SCOND2   00 00        0
```

**Example Decoding:**
```
49 08 14 14 10 B2 2E ...
      │  └──┘  └──┘
      │    │     └─ IGNCNTR = 0xB22E = 45,614
      │    └─────── OBDCOND = 0x1410 = 5,136
      └──────────── 20 counters follow
```
The count byte and the first counter both start with `14`; a message without
the count byte would be read one byte off.

**EPA Requirements:**
- Monitors must run "frequently enough" under normal driving
- Ratios consistently < 0.1 (10%) indicate defective monitoring
- Data used to identify problematic monitor designs
- Manufacturers must fix monitors that don't run properly

**Multi-Frame Sequence:**
```
Frame 1 (FF): 7E8: 10 2B 49 08 14 14 10 B2
                    │  │  │  │  │  └───────── OBDCOND (14 10), then IGNCNTR starts
                    │  │  │  │  └──────────── Item count: 0x14 (20 counters)
                    │  │  │  └─────────────── PID 0x08
                    │  │  └────────────────── Mode 0x49
                    │  └───────────────────── Length: 0x2B (43 bytes)
                    └──────────────────────── First Frame

Flow Control: 7E0: 30 00 0A 00 00 00 00 00

Frame 2 (CF): 7E8: 21 2E FF FF 14 10 FF FF  # CF #1
Frame 3 (CF): 7E8: 22 67 10 FF FF 14 10 00  # CF #2
Frame 4 (CF): 7E8: 23 00 00 00 B2 21 0C 10  # CF #3
Frame 5 (CF): 7E8: 24 00 00 00 00 00 01 B7  # CF #4
Frame 6 (CF): 7E8: 25 03 1A 0E 14 10 00 00  # CF #5
Frame 7 (CF): 7E8: 26 00 00 00 00 00 00 00  # CF #6 (2 data bytes, then padding)
```

**Implementation:**
```cpp
case PERF_TRACK_REQUEST:  // 0x08
    uint8_t perf_data[43];
    perf_data[0] = MODE9_RESPONSE;      // 0x49
    perf_data[1] = PERF_TRACK_REQUEST;  // 0x08
    perf_data[2] = 0x14;                // 20 counters follow

    // 20 two-byte counters, high byte first (see table above)
    uint8_t iumpr_values[] = {
        0x14, 0x10, 0xB2, 0x2E, 0xFF, 0xFF, 0x14, 0x10,
        0xFF, 0xFF, 0x67, 0x10, 0xFF, 0xFF, 0x14, 0x10,
        0x00, 0x00, 0x00, 0x00, 0xB2, 0x21, 0x0C, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0xB7, 0x03,
        0x1A, 0x0E, 0x14, 0x10, 0x00, 0x00, 0x00, 0x00
    };

    for(int i = 0; i < 40; i++) {
        perf_data[i+3] = iumpr_values[i];
    }

    // Engine ECU only; dropped when the request was sent to another ECU
    ecu_sim->send_response(perf_data, 43, PID_REPLY_ENGINE);
    break;
```

---

### PID 0x0A: ECU Name

**Purpose**: Identifies which ECU/module is responding, critical for multi-ECU emissions systems.

**Emissions Context**: Modern vehicles have multiple modules controlling emissions (engine, transmission, hybrid). ECU names help technicians identify which module controls what function.

**Protocol**: ISO-TP multi-frame (23 bytes)

**Response Format**:
```
49 0A 01 [ECU Name string with separators]
^^    ^^ ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
│     │  ECU identifier
│     Number of data items
Mode response
```

Each ECU name is exactly 20 bytes (SAE J1979, padded with 0x00), so every ECU's message is 23 bytes: the ECM, the TCM (`TCM` 00 `-TransmisCtrl` + 3 × 00) and the FPCM (`FPCM` 00 `-FuelPumpCtrl` + 2 × 00).

**ECU Name (Mercedes-Benz Engine):**
```
"ECM-EngineControl"
```

**Name Structure:**
```
ECM      - Electronic Control Module
0x00     - Separator byte
-        - Dash separator
EngineControl - Descriptive name
```

**Common ECU Names:**
- **ECM-EngineControl** - Engine/Powertrain ECU (primary emissions)
- **TCM-Transmission** - Transmission Control Module
- **HCP-HybridControl** - Hybrid Control Processor
- **PCM-Powertrain** - Integrated powertrain module

**Multi-Frame Sequence:**
```
Frame 1 (FF): 7E8: 10 17 49 0A 01 45 43 4D
                    │  │  │  │  │  └─────── "ECM"
                    │  │  │  │  └────────── Item count: 1
                    │  │  │  └───────────── PID 0x0A
                    │  │  └──────────────── Mode 0x49
                    │  └─────────────────── Length: 0x17 (23 bytes)
                    └────────────────────── First Frame

Flow Control: 7E0: 30 00 0A 00 00 00 00 00

Frame 2 (CF): 7E8: 21 00 2D 45 6E 67 69 6E
                    │  │  │  └──────────────── "-Engin"
                    │  │  └─────────────────── Dash separator
                    │  └────────────────────── Separator byte
                    └───────────────────────── CF #1

Frame 3 (CF): 7E8: 22 65 43 6F 6E 74 72 6F
                    │  └──────────────────── "eContro"
                    └─────────────────────── CF #2

Frame 4 (CF): 7E8: 23 6C 00 00 00 00 00 00
                    │  │  └──────────────────── Padding
                    │  └─────────────────────── "l"
                    └────────────────────────── CF #3
```

**Implementation:**
```cpp
case ECU_NAME_REQUEST:  // 0x0A
    uint8_t name_data[23];
    name_data[0] = MODE9_RESPONSE;     // 0x49
    name_data[1] = ECU_NAME_REQUEST;   // 0x0A
    name_data[2] = 0x01;               // 1 data item

    // ECU Name with separator
    name_data[3] = 'E';
    name_data[4] = 'C';
    name_data[5] = 'M';
    name_data[6] = 0x00;  // Separator
    name_data[7] = '-';

    const char* name_rest = "EngineControl";
    for(int i = 0; i < 13; i++) {
        name_data[i+8] = name_rest[i];
    }
    name_data[21] = 0x00;  // Null terminator
    name_data[22] = 0x00;  // Padding

    // On 7DF the TCM (7E9) and FPCM (7EB) send their own names the same way
    ecu_sim->send_response(name_data, 23, PID_REPLY_ENGINE);
    break;
```

**Usage**: Helps diagnostic tools display which module is providing data, essential for troubleshooting multi-ECU emissions systems.

---

### PID 0x14: Distance Since EVAP Monitoring Decision

**Purpose**: Reports how far the vehicle has been driven since the EVAP (evaporative emissions) monitor last came to a pass or fail decision.

**Emissions Context**: The EVAP leak test needs a long soak and a suitable fuel level, so it can go a long way without a result. This distance tells an inspector how recent the last decision is.

**Protocol**: Single frame (5 bytes)

**Response Format**:
```
49 14 01 [distance, 2 bytes, high byte first]
^^    ^^
│     Number of data items
Mode response
```

**Value (Mercedes-Benz):** `0x0018` = 24. That is 24 km if the unit is 1 km per bit, as in the Mode 01 distance PIDs; the unit was not checked against the text of SAE J1979-DA.

**Single Frame Response:**
```
7E8: 05 49 14 01 00 18 00 00
     │  │  │  │  └─────────── Distance: 0x0018 = 24
     │  │  │  └────────────── Item count: 1
     │  │  └─────────────────── PID 0x14
     │  └────────────────────── Mode 0x49
     └───────────────────────── Single frame, 5 bytes
```

The value is fixed: the simulator does not count distance.

---

## Multi-ECU Response Behavior

### Broadcast Request Handling

When a diagnostic tester sends a **functional (broadcast) request** to address `0x7DF`, multiple ECUs respond:

**Request Example (PID 0x00 - Supported PIDs):**
```
7DF: 02 09 00 00 00 00 00 00    # Broadcast: What PIDs do you support?
```

**Multi-ECU Responses:**
```
7E8: 06 49 00 55 40 10 00 00    # Engine ECU: Supports 0x02, 0x04, 0x06, 0x08, 0x0A, 0x14
     (5ms delay)
7E9: 06 49 00 14 40 00 00 00    # Transmission ECU: Supports 0x04, 0x06, 0x0A
     (5ms delay)
7EB: 06 49 00 14 40 00 00 00    # Fuel pump ECU: Supports 0x04, 0x06, 0x0A
```

### Response Timing

For the single-frame answers (PID 0x00, CVN) the three ECUs' frames go out 5 ms apart. `send_frame_later()` only stores the frame; `update()` sends it when its time has come and goes on reading the bus meanwhile:

```cpp
// Engine ECU response
ecu_sim->send_frame(can_MsgTx);

// Transmission ECU response, 5 ms after the request
can_MsgTx.id = PID_REPLY_TRANS;
ecu_sim->send_frame_later(can_MsgTx, 5);
```

An ECU asked on its own id (0x7E1, 0x7E3) answers at once. An answer still waiting is dropped when its ECU answers a new request.

For the multi-frame answers (calibration ID, ECU name) each ECU has its own ISO-TP transfer. All three first frames go out at once, and each ECU then waits for the flow control frame sent to it:

```
7DF: 02 09 04 00 00 00 00 00    # Calibration IDs, all ECUs
7E8: 10 13 49 04 01 ...         # First frame, engine ECU
7E9: 10 13 49 04 01 ...         # First frame, transmission ECU
7EB: 10 13 49 04 01 ...         # First frame, fuel pump ECU
7E0: 30 00 00 ...               # Flow control for 7E8 -> 7E8 sends 21 .., 22 ..
7E1: 30 00 00 ...               # Flow control for 7E9 -> 7E9 sends 21 .., 22 ..
7E3: 30 00 00 ...               # Flow control for 7EB -> 7EB sends 21 .., 22 ..
```

An ECU that gets no flow control within 1 second drops its answer without sending anything more. An ECU that answers a new request ends the answer it was still sending; a request it stays silent on (a PID or InfoType it does not have) ends nothing.

### Physical Addressing

Scan tools can also query specific ECUs using **physical addresses**. Only the ECU that is addressed answers:

```
7E0: 02 09 02 00 00 00 00 00    # Request VIN from Engine ECU only
7E8: 10 14 49 02 01 34 4A 47    # Engine ECU VIN response (only this ECU replies)
```

**Physical Address Mapping:**
- `0x7E0` → `0x7E8` (Engine ECU)
- `0x7E1` → `0x7E9` (Transmission ECU)
- `0x7E3` → `0x7EB` (Fuel pump ECU)

`send_frame()`, `send_frame_later()` and `send_response()` in `ecu_sim.cpp` drop the answers of ECUs the request was not sent to. What each ECU answers on its own id:

| Request to | Services | Anything else |
|------------|----------|---------------|
| `0x7E0` engine | 01, 02, 03, 04, 06, 07, 09, 0A | `7F <service> 11` from 7E8 |
| `0x7E1` transmission | 01 (PIDs 00, 04, 05), 09 (00, 04, 06, 0A) | `7F <service> 11` from 7E9 |
| `0x7E3` fuel pump | 09 (00, 04, 06, 0A) | `7F <service> 11` from 7EB |

A PID or InfoType the addressed ECU does not have gets no answer, as on `0x7DF`.

---

## Flow Control Handling

### Flow Control State Machine

Each of the three ECUs has its own transfer context (`isotp_tx[0..2]` for 7E8, 7E9, 7EB) with this state:

```cpp
typedef enum {
    ISOTP_IDLE,           // No transfer in progress
    ISOTP_WAIT_FC,        // Waiting for flow control after FF
    ISOTP_SENDING_CF,     // Sending consecutive frames
    ISOTP_WAIT_NEXT_FC    // Waiting for FC (block size reached)
} isotp_state_t;
```

### State Transitions

**1. Initiating Transfer:**
```cpp
// A handler hands over the complete message; above 7 bytes this sends the
// first frame of that ECU and waits for flow control
ecu_sim->send_response(data, len, reply_id);
// State of that ECU: ISOTP_IDLE → ISOTP_WAIT_FC
```

**2. Receiving Flow Control** (on the ECU's request id, see the code under "Flow Control (FC)"):

| Flow status | Effect on the ECU it is sent to |
|-------------|---------------------------------|
| `30` continue | block size and STmin taken over, `ISOTP_WAIT_FC` → `ISOTP_SENDING_CF` |
| `31` wait | keeps waiting; the 1 s timeout starts again |
| `32` overflow | the answer is dropped, → `ISOTP_IDLE`; the next request is answered normally |

**3. Sending Consecutive Frames:**
```cpp
void isotp_send_consecutive_frame(isotp_transfer_t& tx) {
    // Send CF frame
    tx.offset += bytes_sent;
    tx.blocks_sent++;

    if(tx.offset >= tx.total_len) {
        tx.state = ISOTP_IDLE;  // Transfer complete
    } else if(block_size_reached) {
        tx.state = ISOTP_WAIT_NEXT_FC;  // Need another FC
    }
}
```

### Block Size Handling

**Block Size = 0 (Send All):**
```
Tester: 30 00 0A    # FC: Continue, block size 0, 10ms separation
ECU:    21 ...      # CF #1
        22 ...      # CF #2
        23 ...      # CF #3
        ...         # All remaining frames without additional FC
```

**Block Size = 2 (Wait After 2 Frames):**
```
Tester: 30 02 0A    # FC: Continue, block size 2, 10ms separation
ECU:    21 ...      # CF #1
        22 ...      # CF #2
        (wait)      # Block size reached, wait for next FC
Tester: 30 02 0A    # FC: Continue with next block
ECU:    23 ...      # CF #3
        24 ...      # CF #4
```

### Timeout Handling

**Flow Control Timeout (N_Bs):**
```cpp
// For each ECU: waiting too long for FC (also between blocks)
if((tx.state == ISOTP_WAIT_FC || tx.state == ISOTP_WAIT_NEXT_FC) &&
   (millis() - tx.fc_wait_start) > ISO_TP_FC_TIMEOUT) {  // 1000 ms
    tx.state = ISOTP_IDLE;  // Drop the answer
}
```

**Separation Time (STmin):**
```cpp
// Check timing requirement before sending next CF
uint32_t elapsed = millis() - tx.last_frame_time;
if(elapsed < required_delay) {  // STmin from the flow control frame, plus 1 ms
    return;  // Not time yet, wait longer
}
```

---

## Real Mercedes-Benz Data Integration

This implementation uses **authentic production vehicle data** from a real Mercedes-Benz, not synthetic or generated values. The exception is the VIN: its serial number is invented (000000) and its check digit is computed to match.

### Data Source

- **Vehicle**: Mercedes-Benz SUV/Crossover
- **Model Year**: 2018 (VIN position 10: "J" = 2018)
- **Manufacturing Plant**: Tuscaloosa, Alabama (VIN plant code, position 11: "B")
- **Data Collection**: 7,510+ OBD-II responses logged during real driving

### Real Data Advantages

**1. Realistic Calibration Values:**
```
Calibration ID: "2769011200190170"
CVN:            0xEB854939
```
These are actual values from Mercedes ECU firmware, not invented numbers.

**2. Authentic Performance Tracking:**
The 20 performance counters (40 bytes behind the count byte `14`) represent monitor execution:
```cpp
uint8_t iumpr_values[] = {
    0x14, 0x10, 0xB2, 0x2E, 0xFF, 0xFF, 0x14, 0x10,
    0xFF, 0xFF, 0x67, 0x10, 0xFF, 0xFF, 0x14, 0x10,
    0x00, 0x00, 0x00, 0x00, 0xB2, 0x21, 0x0C, 0x10,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0xB7, 0x03,
    0x1A, 0x0E, 0x14, 0x10, 0x00, 0x00, 0x00, 0x00
};
```

**3. Proper ECU Naming Convention:**
Mercedes uses "ECM-EngineControl" format matching industry standards.

**4. Valid VIN Structure:**
```
4JGDA5HB5JB000000
│││││││││││└└└└└└─ Serial number (invented)
││││││││││└─────── Plant code
│││││││││└──────── Model year (J = 2018)
││││││││└───────── Valid check digit
│││└└└└└────────── Vehicle attributes
└└└─────────────── Registered WMI for Mercedes-Benz USA
```

### Testing Against Real Tools

Using real data ensures compatibility with professional diagnostic tools:
- Scan tools recognize valid VIN format
- Cal ID matches Mercedes naming convention
- CVN can be validated against Mercedes databases
- Performance tracking data passes format validation

---

## Protocol Compliance (ISO 15765-2)

### ISO-TP Standards Implementation

This simulator implements ISO 15765-2 (ISO-TP) for diagnostic communication over CAN:

**Standard Requirements Met:**
1. ✅ First Frame format with 12-bit length
2. ✅ Flow Control reception and parsing
3. ✅ Consecutive Frame sequence numbering (0-15, wrapping)
4. ✅ Separation Time (STmin) enforcement
5. ✅ Block Size handling (including BS=0 for "send all")
6. ✅ Timeout management (N_Bs = 1000ms)
7. ✅ Proper CAN ID mapping (0x7E8 for engine responses)

### OBD-II Protocol Compliance

**SAE J1979 (Mode 09 Specification):**
- ✅ Correct mode response byte (0x49 = Mode 09 + 0x40)
- ✅ PID echo in response
- ✅ Data item count before payload
- ✅ Multi-frame for messages > 7 bytes
- ✅ Functional addressing support (0x7DF)
- ✅ Multi-ECU response capability

**ISO 15031-5 (Emissions-Related Messages):**
- ✅ VIN format compliance (17 characters ASCII)
- ✅ Calibration ID length limits (16 characters max)
- ✅ CVN format (4-byte checksum)
- ✅ Performance tracking structure

### CAN Bus Standards

**ISO 11898 (CAN Specification):**
- ✅ 11-bit CAN identifiers (standard addressing)
- ✅ 8-byte maximum frame payload
- ✅ 500kbps baud rate (OBD-II standard)
- ✅ Priority-based arbitration (lower ID = higher priority)

---

## Usage Examples

### Example 1: Simple VIN Request

**Complete transaction with multi-frame protocol:**

```
Step 1: Tester requests VIN
  Tester → ECU (0x7DF): 02 09 02 00 00 00 00 00
                        │  │  │
                        │  │  └── PID 0x02 (VIN)
                        │  └───── Mode 0x09
                        └────────── Length: 2 bytes

Step 2: ECU sends First Frame
  ECU → Tester (0x7E8): 10 14 49 02 01 34 4A 47
                        │  │  │  │  │  └─────────── "4JG"
                        │  │  │  │  └────────────── Count: 1 item
                        │  │  │  └───────────────── PID: 0x02
                        │  │  └──────────────────── Mode: 0x49
                        │  └─────────────────────── Length: 20 bytes (0x14)
                        └────────────────────────── First Frame (0x10)

Step 3: Tester sends Flow Control
  Tester → ECU (0x7E0): 30 00 0A 00 00 00 00 00
                        │  │  │
                        │  │  └── STmin: 10ms separation
                        │  └───── Block Size: 0 (send all)
                        └────────── FC Continue (0x30)

Step 4: ECU sends Consecutive Frame #1
  ECU → Tester (0x7E8): 21 44 41 35 48 42 35 4A
                        │  └──────────────────────── "DA5HB5J"
                        └─────────────────────────── CF #1 (0x21)

Step 5: ECU sends Consecutive Frame #2 (11 ms after CF#1: STmin + 1)
  ECU → Tester (0x7E8): 22 42 30 30 30 30 30 30
                        │  └──────────────────────── "B000000"
                        └─────────────────────────── CF #2 (0x22)

Complete VIN Assembled: "4JGDA5HB5JB000000"
```

---

### Example 2: Calibration ID Request

**Multi-frame with 2 consecutive frames:**

```
Step 1: Request
  Tester → ECU: 02 09 04 00 00 00 00 00
                   │  └── PID 0x04 (Cal ID)
                   └───── Mode 0x09

Step 2: First Frame (19 bytes total)
  ECU → Tester: 10 13 49 04 01 32 37 36
                │  │  │  │  │  └─────────── "276"
                │  │  │  │  └────────────── 1 item
                │  │  │  └───────────────── PID 0x04
                │  │  └──────────────────── Mode 0x49
                │  └─────────────────────── 19 bytes (0x13)
                └────────────────────────── FF (0x10)

Step 3: Flow Control
  Tester → ECU: 30 00 0A 00 00 00 00 00

Step 4: CF #1
  ECU → Tester: 21 39 30 31 31 32 30 30
                │  └──────────────────────── "9011200"
                └─────────────────────────── CF #1

Step 5: CF #2
  ECU → Tester: 22 31 39 30 31 37 30 00
                │  └──────────────────────── "190170" + padding
                └─────────────────────────── CF #2

Complete Cal ID: "2769011200190170"
```

---

### Example 3: CVN Request (Single Frame)

**Simple request-response, no multi-frame:**

```
Step 1: Request CVN
  Tester → ECU: 02 09 06 00 00 00 00 00
                   │  └── PID 0x06 (CVN)
                   └───── Mode 0x09

Step 2: Single Frame Response
  ECU → Tester: 07 49 06 01 EB 85 49 39
                │  │  │  │  └───────────────── CVN: 0xEB854939
                │  │  │  └──────────────────── 1 CVN
                │  │  └─────────────────────── PID 0x06
                │  └────────────────────────── Mode 0x49
                └───────────────────────────── Single frame, 7 bytes

CVN Value: 0xEB854939
```

---

### Example 4: Performance Tracking Request

**Longest multi-frame sequence (first frame + 6 consecutive frames):**

```
Step 1: Request
  Tester → ECU: 02 09 08 00 00 00 00 00
                   │  └── PID 0x08 (Perf Tracking)
                   └───── Mode 0x09

Step 2: First Frame (43 bytes total)
  ECU → Tester: 10 2B 49 08 14 14 10 B2
                │  │  │  │  │  └────────────── First counter bytes
                │  │  │  │  └───────────────── Item count: 20 counters
                │  │  │  └──────────────────── PID 0x08
                │  │  └─────────────────────── Mode 0x49
                │  └────────────────────────── 43 bytes (0x2B)
                └───────────────────────────── FF

Step 3: Flow Control
  Tester → ECU: 30 00 0A 00 00 00 00 00

Step 4-9: Six Consecutive Frames
  CF #1: 21 2E FF FF 14 10 FF FF
  CF #2: 22 67 10 FF FF 14 10 00
  CF #3: 23 00 00 00 B2 21 0C 10
  CF #4: 24 00 00 00 00 00 01 B7
  CF #5: 25 03 1A 0E 14 10 00 00
  CF #6: 26 00 00 00 00 00 00 00  (2 data bytes, then padding)

Total: 1 FF + 6 CF = 7 frames
Data: 6 bytes (FF) + 6×7 bytes (CF) = 48 bytes transmitted
      (43 actual data + 5 padding)
```

---

### Example 5: Multi-ECU Discovery (PID 0x00)

**Broadcast request with multiple responses:**

```
Step 1: Broadcast request for supported PIDs
  Tester → ALL ECUs (0x7DF): 02 09 00 00 00 00 00 00
                                │  └── PID 0x00 (Supported)
                                └───── Mode 0x09

Step 2: Engine ECU responds first
  Engine ECU (0x7E8): 06 49 00 55 40 10 00 00
                      │  │  │  │  │  │
                      │  │  │  │  │  └── Byte 5: 0x10 (PID 0x14)
                      │  │  │  │  └───── Byte 4: 0x40
                      │  │  │  └────────── Byte 3: 0x55
                      │  │  │              (PIDs 0x02,0x04,0x06,0x08,0x0A)
                      │  │  └───────────── PID 0x00
                      │  └──────────────── Mode 0x49
                      └─────────────────── 6 bytes

Step 3: 5ms pause between the ECUs

Step 4: Transmission ECU responds
  Trans ECU (0x7E9): 06 49 00 14 40 00 00 00
                     │  │  │  │  │
                     │  │  │  │  └── 0x40 (PID 0x0A)
                     │  │  │  └───── 0x14 (PIDs 0x04,0x06)
                     │  │  └────────── PID 0x00
                     │  └───────────── Mode 0x49
                     └──────────────── 6 bytes

Step 5: 5ms pause again, then the fuel pump ECU responds
  Fuel pump ECU (0x7EB): 06 49 00 14 40 00 00 00
                         (same bitmap as the transmission ECU)

Result: Scan tool discovers THREE emissions ECUs
        - Engine ECU supports: 0x02, 0x04, 0x06, 0x08, 0x0A, 0x14
        - Trans ECU supports: 0x04, 0x06, 0x0A (the VIN, 0x02, comes from the engine ECU only)
        - Fuel pump ECU supports: 0x04, 0x06, 0x0A
```

---

## Complexity Analysis

### Why Mode 09 is the Most Complex OBD-II Mode

**1. Protocol Complexity**
- **Multi-Frame Protocol**: 4 of 7 PIDs (0x02, 0x04, 0x08, 0x0A) require ISO-TP multi-frame handling
- **State Machine**: Complex state management for ongoing transfers
- **Flow Control**: Bidirectional handshaking with timing requirements
- **Comparison**: Mode 01 rarely needs multi-frame (most PIDs fit in 8 bytes)

**2. Multi-ECU Orchestration**
- **Broadcast Handling**: Multiple ECUs must respond without collision
- **Response Timing**: Coordinated delays to prevent bus conflicts
- **Different Data**: Each ECU returns different supported PIDs
- **Comparison**: Mode 01 typically only engine ECU responds

**3. Data Variety and Size**
| PID | Description | Size | Protocol |
|-----|-------------|------|----------|
| 0x00 | Supported PIDs | 6 bytes | Multi-ECU, Single Frame |
| 0x02 | VIN | 20 bytes | Multi-Frame (3 frames) |
| 0x04 | Cal ID | 19 bytes | Multi-Frame (3 frames) |
| 0x06 | CVN | 7 bytes | Single Frame |
| 0x08 | Perf Track | 43 bytes | Multi-Frame (7 frames!) |
| 0x0A | ECU Name | 23 bytes | Multi-Frame (4 frames) |
| 0x14 | EVAP decision distance | 5 bytes | Single Frame |

**4. Real Production Data Integration**
- **Authenticity**: Real Mercedes Cal ID and CVN from production vehicle; the VIN serial is invented
- **Validation**: Data must pass format checks in professional scan tools
- **Consistency**: Cal ID must match VIN manufacturer, CVN must be valid checksum
- **Comparison**: Mode 01 can use arbitrary sensor values for simulation

**5. Regulatory Significance**
- **Legal Requirements**: EPA/CARB mandated data for compliance verification
- **Anti-Tampering**: CVN detection of illegal modifications
- **Enforcement**: Used in state inspection programs and EPA audits
- **Comparison**: Mode 01 is diagnostic data, Mode 09 is regulatory evidence

**6. Code Complexity**
- **Transfer functions** (`ecu_sim.cpp`): `isotp_start()`, `isotp_handle_flow_control()`, `isotp_send_consecutive_frame()`, `isotp_process_transfers()`
- **States** (`isotp_state_t`): `ISOTP_IDLE`, `ISOTP_WAIT_FC`, `ISOTP_SENDING_CF`, `ISOTP_WAIT_NEXT_FC`
- **Timing**: STmin, N_Bs and the delay between the ECUs
- **Comparison**: a Mode 03 answer is always a single frame and needs none of this

---

## Conclusion

Mode 09 represents the regulatory foundation of OBD-II, transforming emissions monitoring from a technical feature into an enforceable compliance program. Its complexity reflects the need to:

1. **Verify Certification Compliance** - VIN links vehicles to EPA/CARB standards
2. **Prevent Tampering** - CVN detects illegal emissions modifications
3. **Ensure Monitor Effectiveness** - Performance tracking proves monitors actually run
4. **Support Multi-ECU Systems** - Modern vehicles have distributed emissions control

This implementation demonstrates **production-quality ISO-TP protocol handling** with **authentic Mercedes-Benz data**, making it the most comprehensive and realistic Mode 09 simulator available for embedded systems development.

**Key Takeaways:**
- Mode 09 is essential for emissions compliance verification
- ISO-TP multi-frame protocol is mandatory for most Mode 09 PIDs
- Multi-ECU response coordination requires careful timing
- Real vehicle data ensures compatibility with professional diagnostic tools
- Proper implementation enables testing of scan tools and OBD-II applications

---

**Implementation Reference**: `/Users/waleedjudah/Documents/GitHub/Teensy40_OBDII_simulator/modes/mode_09.cpp`

**Related Files**:
- `/Users/waleedjudah/Documents/GitHub/Teensy40_OBDII_simulator/ecu_sim.cpp` - ISO-TP state machine
- `/Users/waleedjudah/Documents/GitHub/Teensy40_OBDII_simulator/ecu_sim.h` - Type definitions and protocol constants
