# Teensy 4.0 OBD-II CAN Bus ECU Simulator

An advanced OBD-II emissions monitoring simulator for Teensy 4.0 with comprehensive vehicle diagnostics support, dynamic driving simulation, and real Mercedes-Benz data.

## Understanding OBD-II: An Emissions Program

**Important Context**: OBD-II is fundamentally an emissions control program, not a general diagnostic system. Mandated by the EPA and CARB since January 1, 1996, OBD-II focuses exclusively on emissions-related functions:

- **Covered Systems**: Engine, transmission, and drivetrain components that affect emissions
- **Not Covered**: Body controls, ABS, airbags, lighting (manufacturer-specific, not OBD-II)
- **Primary Purpose**: Monitor and ensure vehicles maintain emissions compliance throughout their operational life
- **Standards**: Based on SAE J1979 recommendations, adopted by EPA for emissions monitoring

This simulator accurately reproduces the emissions monitoring aspects of OBD-II, providing realistic data that matches real-world emissions testing scenarios.

## Features

### Complete OBD-II Emissions Protocol Support

This simulator implements 8 of the 10 OBD-II modes:

#### Mode 01 - Request Current Powertrain Data (44 PIDs Implemented)
**Purpose**: Provide access to current LIVE emissions-related data values. These must be actual sensor readings, not defaults or substitutes.

- **Engine Performance**: RPM, speed, coolant temp (affects cold-start emissions), intake temp
- **Fuel System**: Fuel trims (STFT/LTFT) for maintaining stoichiometric ratio (14.7:1)
- **Emission Controls**: O2 sensors (primary feedback), catalyst temps, EVAP system
- **Throttle/Load**: Engine load calculations for emissions optimization
- **Environmental**: Ambient temp, barometric pressure (altitude compensation)
- **Diagnostic**: Monitor status (shows which emissions tests have run)

#### Mode 02 - Request Freeze Frame Data (Fully Implemented)
**Purpose**: Access emissions-related data stored at the moment a DTC was set. Critical for diagnosing intermittent emissions problems.

- Captures the values Mode 01 was reporting at the moment SW1 set the fault
- Stores 2 independent freeze frames for multiple DTCs
- Preserves data for technician diagnosis even after fault clears

#### Mode 03 - Request Emissions-Related DTCs (Implemented)
**Purpose**: Retrieve stored emissions-related "P" codes that have "matured" and triggered the MIL.

- Returns P0100 (mass air flow circuit) while the fault is set with SW1
- Returns P0200 (injector circuit) together with it
- No fault: `43 00`

#### Mode 04 - Clear/Reset Emissions Diagnostic Information (Implemented)
**Purpose**: Comprehensive reset of ALL emissions-related diagnostic data.

- Clears the confirmed and pending DTCs and turns off the MIL; permanent DTCs (Mode 0A) stay
- Erases freeze frame data
- Resets the catalyst, EVAP, O2 sensor, O2 heater and EGR monitors to "not complete" (Mode 01 PID 01 and 41)
- Restarts warm-ups (PID 30) and distance (PID 31) since clear at 0, and zeroes the Mode 06 results
- No drive cycle is simulated: all of this stays reset until the board is powered off and on

#### Mode 09 - Request Vehicle Information (Fully Implemented)
**Purpose**: Access vehicle identification and calibration data for emissions compliance verification.

- **VIN**: Links vehicle to its emissions certification (4JGDA5HB5JB000000)
- **Calibration ID**: Identifies emissions software version (2769011200190170)
- **CVN**: Checksum prevents tampering with emissions tune (EB854939)
- **ECU Name**: Identifies responding emissions module (ECM-EngineControl)
- **Performance Tracking**: Monitors how often emissions tests run
- **ISO-TP Protocol**: Multi-frame support for long messages

#### Mode 06 - Request On-Board Monitoring Test Results (Implemented)
**Purpose**: The measured values and limits behind the readiness bits.

- `06 00`, `06 20` ... `06 A0`: which monitor IDs (MIDs) have results
- Results for six MIDs of the engine ECU: O2 sensor (01), catalyst (21), EGR (31), EVAP 0.020" (3C), O2 sensor heater (41), misfire (A1)
- Every test passes; after Mode 04 value and limits read 0 until the board is powered off and on

#### Mode 07 - Request Pending DTCs (Implemented)
**Purpose**: Codes detected in the current or last driving cycle.

- No fault: `47 00`. Fault set with SW1: the same two codes as Mode 03
- Cleared by Mode 04

#### Mode 0A - Request Permanent DTCs (Implemented)
**Purpose**: Codes a scan tool cannot erase.

- Stored together with the Mode 03 codes when the fault is set with SW1
- Still reported after Mode 04; gone when the fault is taken away with SW1 or the board is powered off and on

#### Modes Not Implemented

- **Mode 05**: O2 sensor test results (legacy, replaced by Mode 06 on CAN systems)
- **Mode 08**: Bidirectional control (mainly EVAP system testing)

A functional request (7DF) for one of these gets no answer; a request sent to one ECU (7E0, 7E1, 7E3) gets `7F <mode> 11` (service not supported) from that ECU.

### Dynamic Emissions Simulation

While Mode 01 requests keep arriving, the simulator picks one of five driving states at random every 10 seconds and updates its values every 100 ms:

| State | Engine speed | Vehicle speed | Throttle |
|-------|--------------|---------------|----------|
| **IDLE** | about 610 RPM | 0 km/h | 11.8% |
| **CITY** | about 1,000 RPM | 15-49 km/h | 25% |
| **ACCELERATING** | about 1,800 RPM | rises 2 km/h per step, up to 80 km/h | 50% |
| **HIGHWAY** | about 1,600 RPM | 77-79 km/h | 29% |
| **BRAKING** | falls towards idle | falls 3 km/h per step, down to 0 | 0% |

- Calculated load and mass air flow follow the state; coolant temperature and the other values are fixed (taken from the logged car)
- O2 sensor voltage moves between 0.35 V and 0.55 V
- A scanner that stops polling Mode 01 freezes the simulation until it polls again

## Architecture

### Modular Mode System

The codebase uses a plugin-based architecture where each OBD-II mode is implemented in its own file and automatically registered at compile time.

**File Structure:**
```
Teensy40_OBDII_simulator/
├── ecu_sim.cpp              # Core ECU logic (291 lines, down from 1,133)
├── ecu_sim.h                # Type definitions and declarations
├── mode_registry.h          # Mode registration system
├── mode_registry.cpp        # Registry implementation
├── mode_includes.h          # Auto-includes all modes
└── modes/                   # Mode implementations
    ├── mode_01.cpp          # Current Data (44 PIDs, 590 lines)
    ├── mode_02.cpp          # Freeze Frame (206 lines)
    ├── mode_03.cpp          # DTCs (88 lines)
    ├── mode_04.cpp          # Clear DTCs
    ├── mode_06.cpp          # Monitor Test Results
    ├── mode_07.cpp          # Pending DTCs
    ├── mode_09.cpp          # Vehicle Info
    └── mode_0A.cpp          # Permanent DTCs
```

### Adding New Modes

To add a new OBD mode (e.g., Mode 08 - Bidirectional Control):

1. **Create** `modes/mode_08.cpp`:
```cpp
#include "mode_registry.h"
#include <FlexCAN_T4.h>

extern FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> can1;
extern ecu_t ecu;

bool handle_mode_08(CAN_message_t& can_MsgRx,
                    CAN_message_t& can_MsgTx,
                    ecu_simClass* ecu_sim) {
    if (can_MsgRx.buf[1] != MODE8) return false;

    // Your Mode 08 implementation here

    return true;
}

static ModeRegistrar mode_08_registrar(MODE8, handle_mode_08, "Bidirectional Control");
```

2. **Add to** `mode_includes.h`:
```cpp
#include "modes/mode_08.cpp"
```

3. **Done!** The mode automatically registers and is available.

### Benefits

- **Separation of Concerns**: Each mode is self-contained
- **Easy Testing**: Test modes independently
- **Code Clarity**: Main file reduced by 74% (842 lines)
- **Extensibility**: Add modes without modifying core code
- **Automatic Registration**: No manual dispatcher updates needed

## Documentation

Comprehensive technical documentation is available in the `docs/` directory:

### Mode Documentation

Each OBD-II mode has detailed documentation with protocol specifications, formulas, and usage examples:

- **[MODE_01.md](docs/MODE_01.md)** - Current Powertrain Data (45 PIDs)
  - Complete SAE J1979 formula reference
  - All 45 PIDs with data ranges and examples
  - Dynamic driving simulation states
  - Multi-ECU response behavior

- **[MODE_02.md](docs/MODE_02.md)** - Freeze Frame Data
  - Fault condition capture mechanism
  - 2 independent freeze frame storage
  - DTC association (P0100, P0200)
  - Data persistence until Mode 04 clear

- **[MODE_03.md](docs/MODE_03.md)** - Request Emissions DTCs
  - Emissions diagnostic trouble codes
  - DTC format and encoding
  - MIL (Check Engine Light) relationship

- **[MODE_04.md](docs/MODE_04.md)** - Clear Diagnostic Information
  - Comprehensive emissions data reset
  - What gets cleared and implications
  - Post-repair verification workflow

- **[MODE_09.md](docs/MODE_09.md)** - Vehicle Information
  - VIN, Calibration ID, CVN retrieval
  - ISO-TP multi-frame protocol
  - Real Mercedes-Benz data integration
  - Compliance verification

## Hardware Requirements

- **Teensy 4.0** microcontroller
- **CAN Bus transceiver**: MCP2562 (5 V supply, separate VIO pin for 3.3 V logic)
- **OBD-II connector** wiring
- Optional: Status LEDs (red/green)

### Pin Connections
```
Teensy 4.0    ->  MCP2562 (8-pin DIP/SOIC)
Pin 22 (CTX1) ->  TXD  (pin 1)
Pin 23 (CRX1) ->  RXD  (pin 4)
GND           ->  VSS  (pin 2)
VIN (5V)      ->  VDD  (pin 3)
3.3V          ->  VIO  (pin 5)
GND           ->  STBY (pin 8)

OBD-II socket ->  MCP2562
Pin 6         ->  CANH (pin 7)
Pin 14        ->  CANL (pin 6)

Status LEDs:
Pin 13        ->  Built-in LED
Pin 9         ->  Red LED (optional)
Pin 8         ->  Green LED (optional)
```

- **VDD needs 4.5 to 5.5 V** (Microchip datasheet DS20005167): it does not work from 3.3 V. VIN carries the 5 V of the USB port.
- **VIO sets the logic level** and goes to 3.3 V: the Teensy 4.0 pins do not tolerate 5 V. A transceiver without such a pin (the MCP2561, for example) drives RXD at 5 V; use a 3.3 V transceiver instead of it.
- **STBY must be tied to GND**: left open, the chip pulls it high and stays in standby, where it does not transmit.

## Installation

### Prerequisites

1. Install [Teensyduino](https://www.pjrc.com/teensy/teensyduino.html) for Arduino IDE
2. Install required library:
   - FlexCAN_T4 (via Library Manager)
3. Install Teensy Loader (choose one):
   - **[Teensy Loader GUI](https://www.pjrc.com/teensy/loader.html)** - Graphical application
   - **[Teensy Loader CLI](https://www.pjrc.com/teensy/loader_cli.html)** - Command-line tool
     ```bash
     # macOS
     brew install teensy_loader_cli

     # Linux
     sudo apt-get install teensy-loader-cli

     # From source
     git clone https://github.com/PaulStoffregen/teensy_loader_cli
     cd teensy_loader_cli
     make
     ```

### Setup

1. Clone this repository:
   ```bash
   git clone https://github.com/Wal33D/Teensy40_OBDII_simulator.git
   cd Teensy40_OBDII_simulator
   ```

2. **Option A: Arduino IDE**
   - Open `Teensy40_OBDII_simulator.ino` in Arduino IDE
   - Select **Tools > Board > Teensy 4.0**
   - Select **Tools > USB Type > Serial**
   - Click Upload

3. **Option B: Command Line (Recommended)**
   ```bash
   # Compile
   arduino-cli compile --fqbn teensy:avr:teensy40 .

   # Upload with CLI loader
   teensy_loader_cli --mcu=TEENSY40 -w -v build/Teensy40_OBDII_simulator.ino.hex
   ```

## Flashing Firmware with Teensy Loader GUI

---

### Overview

**Flashing Method:** Graphical User Interface
**Estimated Time:** 5-10 seconds
**Difficulty:** Beginner-friendly

| Step | Action | Duration |
|------|--------|----------|
| 1 | Press program button | Instant |
| 2 | Select HEX file | ~1 second |
| 3 | Verify configuration | ~1 second |
| 4 | Automatic flashing | 3-5 seconds |
| 5 | Reboot and run | 1-2 seconds |

---

### Step-by-Step Guide

#### **Step 1: Prepare Your Device**

Press the **program button** on your Teensy 4.0 device to put it into bootloader mode. The Teensy Loader application will automatically detect the device and show it as ready to program.

<div align="center">
  <img src="teensy_loader_screenshots/teensy_loader_press_button_on_device.png" alt="Press Button on Device" width="225"/>
  <br/>
  <em>Teensy Loader detecting device in bootloader mode</em>
</div>

---

#### **Step 2: Select the HEX File**

Click **"Open HEX File"** in the Teensy Loader and navigate to your compiled firmware:

```
build/Teensy40_OBDII_simulator.ino.hex
```

<div align="center">
  <img src="teensy_loader_screenshots/teensy_loader_select_file.png" alt="Select Hex File" width="600"/>
  <br/>
  <em>File selection dialog - navigate to your build directory</em>
</div>

---

#### **Step 3: Verify Configuration**

Before flashing, confirm the following settings:

- ✅ Correct **board type** (Teensy 4.0) is selected
- ✅ **HEX file path** displays correctly
- ✅ Device shows as **connected** (green indicator)

<div align="center">
  <img src="teensy_loader_screenshots/teensy_loader_ready_to_flash.png" alt="Ready to Flash" width="225"/>
  <br/>
  <em>Configuration verified and ready to flash</em>
</div>

---

#### **Step 4: Automatic Flashing**

The Teensy Loader will automatically begin the flashing sequence:

| Phase | Description | Status |
|-------|-------------|--------|
| **Erase** | Clearing existing firmware | In progress... |
| **Write** | Programming new firmware | In progress... |
| **Verify** | Confirming successful flash | Completed ✓ |

<div align="center">
  <img src="teensy_loader_screenshots/teensy_loader_success_flashed.png" alt="Flashing Success" width="225"/>
  <br/>
  <em>Firmware successfully flashed and verified</em>
</div>

---

#### **Step 5: Reboot and Run**

Once flashing completes, the Teensy will automatically **reboot** and begin running your OBD-II simulator firmware. The status LEDs should activate with their normal operating patterns.

<div align="center">
  <img src="teensy_loader_screenshots/teensy_loader_success_reboot.png" alt="Reboot Complete" width="225"/>
  <br/>
  <em>Device rebooted successfully - simulator is now running</em>
</div>

---

### Important Notes

| ⚠️ | **Safety Precautions** |
|---|------------------------|
| ⏱️ | The entire process takes approximately **5-10 seconds** |
| 🔌 | **Do not disconnect** the device during flashing |
| 🔄 | If flashing fails, press the program button again and retry |
| 💾 | The Teensy will remember the last HEX file loaded for quick re-flashing |
| 📍 | Ensure you're in the correct project directory when selecting the HEX file |

---

## Usage

1. Connect the Teensy to a scan tool or a bench harness (an OBD-II socket wired to the CAN transceiver)
2. Power on the device (via USB or OBD-II connector)
3. The simulator answers the scan tool's requests; it sends nothing on its own
4. LEDs indicate status:
   - **Green**: flashes for each request received
   - **Red**: on while the fault is set (MIL on); SW1 sets the fault and takes it away
   - **Built-in LED**: heartbeat, toggles once a second

**Do not plug the simulator into a vehicle.** It answers as ECUs 7E8, 7E9 and 7EB, the ids the car's own engine and transmission ECUs use, and would disturb the car's diagnostic bus.

## Testing

Compatible with any OBD-II scanner or software:
- **Torque Pro** (Android)
- **OBD Fusion** (iOS/Android)
- **ScanTool.net OBDLink**
- **ELM327** based tools
- Custom diagnostic software

### Host tests (no hardware)

`make test` builds the protocol code (`ecu_sim.cpp`, `mode_registry.cpp`, `modes/*.cpp`) with the computer's own C++ compiler against small fakes of the Arduino, Bounce and FlexCAN_T4 calls (`test/fake/`), sends request frames to the simulator and checks the reply frames byte by byte. It needs only `make` and `clang++`: no Teensy toolchain, no downloads.

```bash
make test             # every test
make test T=mode_03   # only tests whose name contains "mode_03"
```

The tests live in `test/test_*.cpp`; `test/harness.h` describes the helpers. A passing host test shows that the bytes on the bus follow the standard; it does not replace a run on the Teensy with a real scanner.

## Data Accuracy

All simulated values except the VIN, whose serial is invented, are based on real vehicle data:
- **Source Vehicle**: Mercedes-Benz
- **Data Points**: 7,510+ logged OBD responses
- **Driving Conditions**: Real-world idle, city, highway, and braking scenarios
- **Protocol Compliance**: ISO 15765-4 CAN (11-bit, 500kbps)

## Code Statistics

### Evolution from Original
- **Original Code**: 199 lines (basic 8 PIDs)
- **Enhanced Code v2.0**: 1,085+ lines (44 PIDs + modes)
- **Modular Refactor v3.0**: 1,711 lines across modular files
- **Growth Factor**: 8.6x from original
- **Code Reduction**: Main file reduced 74% (842 lines) via modularization
- **New Features**: 81 additional switch cases
- **Protocol Support**: ISO-TP multi-frame handling

### File Structure (Modular Architecture)
```
Teensy40_OBDII_simulator/
├── Teensy40_OBDII_simulator.ino  # Main sketch (72 lines)
├── ecu_sim.cpp                    # Core ECU logic (291 lines)
├── ecu_sim.h                      # Type definitions (284 lines)
├── mode_registry.h                # Mode registration system (122 lines)
├── mode_registry.cpp              # Registry implementation (3 lines)
├── mode_includes.h                # Auto-include all modes (21 lines)
├── modes/
│   ├── mode_01.cpp                # Current Data - 44 PIDs (590 lines)
│   ├── mode_02.cpp                # Freeze Frame (206 lines)
│   ├── mode_03.cpp                # DTCs (88 lines)
│   ├── mode_04.cpp                # Clear DTCs (79 lines)
│   └── mode_09.cpp                # Vehicle Info (348 lines)
├── CHANGELOG.md                   # Detailed change history
└── README.md                      # This file
```

### Metrics by Version
| Metric | v1.0 (Original) | v2.0 (Enhanced) | v3.0 (Modular) | v3.1 (Protocol) |
|--------|-----------------|-----------------|----------------|-----------------|
| Total Lines | 337 | 1,485 | 1,711 | 1,719 |
| OBD Modes | 3 | 5 | 5 | 5 |
| Mode 01 PIDs | 8 | 44 | 44 | 45 |
| Files | 3 | 3 | 12 | 17 |
| Largest File | 199 lines | 1,133 lines | 590 lines | 598 lines |
| Modularity | None | None | Full | Full |
| Protocol Compliance | Partial | Partial | Partial | Partial (host-tested, see `make test`) |

## Version History

### v3.1.0 (2024) - Protocol Compliance & Documentation by Wal33D
- **Critical Protocol Fixes**: 23 protocol bugs corrected
  - Fixed 20 missing CAN IDs (PIDs 0x31-0x58)
  - Corrected O2 voltage range (0.35V-0.55V per spec)
  - Fixed fuel rail pressure formula (400 kPa realistic value)
  - Added missing PID 0x14 (O2 Voltage) handler
  - Updated supported PID bitmasks for accuracy
- **Comprehensive Documentation**: 5 detailed mode guides in docs/
  - MODE_01.md: All 45 PIDs with SAE J1979 formulas
  - MODE_02.md: Freeze frame data capture and storage
  - MODE_03.md: Emissions DTC retrieval
  - MODE_04.md: Diagnostic data clearing
  - MODE_09.md: Vehicle information and ISO-TP protocol
- **Build Verified**: Successful compilation and flash to Teensy 4.0
- **Real-World Testing**: Confirmed working with Bluetooth OBD dongles

### v3.0.0 (2024) - Modular Architecture Refactor by Wal33D
- Complete architectural refactoring to modular plugin system
- Each OBD mode in separate file (modes/mode_XX.cpp)
- Automatic mode registration system
- Main file reduced by 74% (842 lines)
- Easy extensibility - add modes without modifying core
- Improved code organization and maintainability
- Added comprehensive architecture documentation

### v2.0.0 (2024) - Major Enhancement by Wal33D
- Added 36 new Mode 01 PIDs
- Implemented Mode 02 (Freeze Frame)
- Implemented Mode 09 (Vehicle Information)
- Dynamic driving state simulation
- ISO-TP multi-frame protocol support
- Real Mercedes-Benz data integration

### v1.0.0 (2022) - Original by skpang.co.uk
- Basic Mode 01 (8 PIDs)
- Mode 03/04 DTC support
- Static potentiometer-based values

## Technical Details

### CAN Configuration
- **Baud Rate**: 500kbps (standard OBD-II)
- **CAN ID Request**: 0x7DF (broadcast) or 0x7E0 (ECU specific)
- **CAN ID Response**: 0x7E8
- **Protocol**: ISO 15765-4

### Response Format
```
Standard Response: [Mode+0x40] [PID] [Data...]
Example Mode 01: 41 0C XX XX (RPM response)
Example Mode 09: 49 02 01 [VIN data...] (VIN response)
```

### Multi-Frame Messages (ISO-TP)
For responses > 8 bytes (like VIN):
1. First Frame: `10 [length] [data...]`
2. Flow Control: Wait for `30 00 00`
3. Consecutive Frames: `21 [data...]`, `22 [data...]`

## Contributing

Contributions are welcome! Please ensure:
1. Code follows existing style
2. Comments explain complex logic
3. Test with real OBD-II scanners
4. Update CHANGELOG.md

## License

This project is based on original work by skpang.co.uk (2022) with significant enhancements.

## Author

**Enhanced Version (v2.0.0)**
- Waleed Judah (Wal33D)
- Email: aquataze@yahoo.com
- GitHub: [@Wal33D](https://github.com/Wal33D)

**Original Version (v1.0.0)**
- skpang.co.uk
- [Product Page](https://www.skpang.co.uk/collections/teensy/products/teensy-4-0-obdii-can-bus-ecu-simulator-with-teensy-4-0)

## Acknowledgments

- Original simulator framework by skpang.co.uk
- FlexCAN_T4 library by tonton81
- Real vehicle data from Mercedes-Benz diagnostics
- OBD-II PID documentation from Wikipedia

---

**Note**: This simulator is for educational and development purposes. Always comply with local regulations when working with vehicle systems.