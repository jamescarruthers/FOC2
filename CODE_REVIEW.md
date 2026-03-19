# Code Review: FOC2 - Smart Brushless Servo Controller

## Project Overview

FOC2 is a **Field-Oriented Control (FOC) firmware** for the **B-G431B-ESC1** STM32 Discovery board (~$18), turning it into a smart brushless servo controller. It targets robotics, gimbals, and drone applications using BLDC motors with absolute position sensors.

**Target MCU:** STM32G431CB (ARM Cortex-M4, 170MHz, hardware CORDIC)
**License:** MIT

---

## Repository Structure

```
FOC2/
├── 00-Doc/              # Hardware photos, wiring diagrams, datasheets
├── 01-Firmware/
│   ├── B-G431B-ESC1-v3/ # Primary FOC firmware (v3.0) ← main codebase
│   └── testPositionControl/ # Reference test using ST Motor Control SDK
├── 02-GUI/
│   ├── SBSUtility V2/   # Legacy Python GUI
│   └── SBSUtility V3/   # Current Python/Tkinter GUI tool
├── 03-Hardware/          # Motor & sensor reference docs (AS5600, various motors)
├── 04-Configure/         # Pre-tuned motor configuration profiles
└── README.md
```

---

## Core Features & Functions

### 1. Field-Oriented Control Engine (`foc.c` / `foc.h`)

The heart of the system. Runs a closed-loop FOC algorithm at **16 KHz** in the ADC interrupt.

**Key functions:**

| Function | Purpose |
|----------|---------|
| `API_FOC_Init()` | Initializes PWM (TIM1), op-amps, ADC with DMA, CORDIC processor |
| `API_FOC_Torque_Update()` | Main FOC loop: Clarke → Park → PI controllers → inverse Park → SVM PWM |
| `API_FOC_It()` | ADC interrupt handler; collects 3-phase current samples, triggers FOC update |
| `API_FOC_Calibrate()` | Auto-calibrates electrical angle offset and motor direction |
| `API_FOC_Service_Update()` | Low-frequency monitoring (temperature, voltage) at 100 Hz |

**FOC State Machine:**
- `FOC_STATE_IDLE` — Motor braked, still runs Clarke/Park transforms for current monitoring
- `FOC_STATE_TORQUE_CONTROL` — Normal closed-loop operation with PI current controllers
- `FOC_STATE_FLUX_CONTROL` — Open-loop voltage drive, used during calibration

**Signal Processing Chain (16 KHz):**
1. ADC samples 3-phase currents via DMA (triggered by TIM1 PWM center-aligned)
2. Clarke transformation (3-phase → α/β)
3. Park transformation (α/β → d/q) using hardware CORDIC for sin/cos
4. PI controllers on Id (flux) and Iq (torque) with anti-windup clamping
5. Voltage norm saturation (Umax = Udc/√3)
6. Inverse Park/Clarke → Space Vector Modulation → PWM outputs

### 2. PID Controllers (`pid.h`)

Multiple PID variants with anti-windup:

| Function | Rate | Use |
|----------|------|-----|
| `pi_process_antiwindup_clamp()` | 16 KHz | Flux/torque current loops (placed in CCMRAM) |
| `pid_process_antiwindup_clamp_with_ff()` | 4 KHz | Position/velocity loops with feed-forward (CCMRAM) |
| `pid_process_antiwindup_back_calculation()` | — | Alternative anti-windup method |

### 3. Position Sensors (`position_sensor.c`, `as5600.c`, `as5048a.c`)

Abstraction layer supporting two absolute magnetic encoders:

| Sensor | Interface | Resolution | Driver |
|--------|-----------|------------|--------|
| AS5600 | I2C | 12-bit | `as5600.c` (478 lines) |
| AS5048A | PWM | 14-bit | `as5048a.c` (233 lines) |

Both provide: single/multi-turn angle tracking, velocity estimation from position derivatives, and configurable EWMA filtering.

### 4. Control Modes (in `main.c` main loop at 4 KHz)

- **Position control** — PID with min/max position limits, velocity feed-forward
- **Velocity control** — PID with max velocity limiter
- **Torque control** — Direct current setpoint to FOC
- **Feed-forward** — Torque and flux current feed-forward for improved dynamic response

### 5. Communication Protocols

**USB/Serial Protocol** (`protocol.c`, `serial.c`):
- Dynamixel 2.0-compatible packet format with CRC-16 CCITT
- Full read/write access to all EEPROM and RAM registers
- Used by the GUI tool for configuration and testing

**CAN Bus Protocol** (in `main.c`):
- Variable-size control frames (16/32/48/64-bit payloads)
- Arm/disarm mechanism (0xFFFFFFFFFFFFFFFF to arm)
- 1-second watchdog timeout — auto-disarms on bus silence
- Feedback frames with position and torque data (ID = 0x10 + device_id)

### 6. Register System (`control_table.h`, `control_table.c`)

Dynamixel-compatible register map (~180 registers):

- **EEPROM (0x00–0x54):** Persistent configuration — device ID, PID gains, motor parameters, limits, calibration data
- **RAM (0x80–0xB2):** Real-time state — goal/present position, velocity, torque, temperature, voltage, errors

### 7. Safety & Monitoring

| Protection | Mechanism |
|------------|-----------|
| Over-temperature | NTC thermistor → configurable limit with 12°C hysteresis |
| Over/under-voltage | Bus voltage monitoring with min/max configurable limits |
| Over-speed | Velocity check triggers immediate brake |
| Over-current | Configurable maximum current limit |
| Position sensor fault | Sensor status/timeout monitoring |
| CAN watchdog | 1-second timeout auto-disarms motor |
| Hardware error register | Any error bit set → immediate motor brake |

### 8. GUI Tool (`02-GUI/SBSUtility V3/`)

Python/Tkinter application with:
- Real-time register read/write
- EEPROM configuration editor
- Live telemetry tracing/plotting
- Serial port selection
- Haptic control examples

---

## Code Quality Observations

### Strengths

1. **Performance-critical code in CCMRAM** — FOC and PID functions use `__attribute__((section (".ccmram")))` for fastest execution on Cortex-M4
2. **Hardware CORDIC** — Uses STM32G4's dedicated CORDIC coprocessor for sin/cos, avoiding software trig
3. **Clean sensor abstraction** — Easy to swap between AS5600 and AS5048A via a single `#define`
4. **Comprehensive safety** — Multiple independent fail-safe mechanisms (temperature, voltage, speed, CAN timeout)
5. **Well-structured register system** — Dynamixel-compatible protocol enables ecosystem interoperability
6. **Auto-calibration** — Motor direction detection and electrical angle offset calibration work reliably

### Areas for Improvement

1. **Missing braces in CAN receive handler** (`main.c:215-216`) — The `while` loop wrapping `HAL_FDCAN_GetRxMessage` is missing braces, which means only the `if` condition is in the loop body. This is a potential bug:
   ```c
   while( HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1,FDCAN_RX_FIFO0)!=0)
   // missing brace here
   if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK)
   ```

2. **Duplicated Clarke/Park code** (`foc.c:397-413` vs `foc.c:427-432`) — The same Clarke and Park transformation is copy-pasted between `FOC_STATE_IDLE` and `FOC_STATE_TORQUE_CONTROL`. This could be extracted to reduce duplication and maintenance risk.

3. **Repeated "FIX 2/SQRT3" comments** (`foc.c:402-406`) — Five identical `// FIX 2/SRT3` comments in the IDLE state suggest an unresolved TODO. The Clarke transformation uses the amplitude-invariant form (`2/3` scaling) in one place — this may need the power-invariant form (`√(2/3)` scaling) depending on the application.

4. **Magic numbers** — Several hard-coded constants lack explanation:
   - `motor_current_input_adc_KmA = -29.41f` (foc.c:79)
   - `R60 = 4700.0f`, `Beta = 3455.0f` in temperature calculation (foc.c:169-175)
   - `0.5f` threshold in pole pair validation (foc.c:317)
   - Calibration voltage `3.0V` (foc.c:242)

5. **Race conditions on shared registers** — The `regs[]` array is accessed from both the CAN ISR (`HAL_FDCAN_RxFifo0Callback`) and the main loop / FOC ISR without synchronization. While 8-bit writes are atomic on Cortex-M4, multi-byte values (16-bit position, velocity) composed from two register writes could be read in a torn state.

6. **Redundant synchro register clear** (`foc.c:256`) — `regs[REG_MOTOR_SYNCHRO_H] = 0` is written twice during calibration.

7. **CAN payload length decoding** (`main.c:228`) — The line `RxHeader.DataLength>>16U` relies on ST HAL internal encoding of DLC. This is fragile and undocumented; using `HAL_FDCAN_GetRxMessageDataLength()` or a lookup table would be more robust.

8. **No volatile qualifier on shared FOC variables** — Variables like `setpoint_torque_current_mA` and `setpoint_flux_current_mA` are written from the main loop and read from the ISR. While the compiler may not optimize these away currently, they should be marked `volatile` or accessed through proper barriers for correctness.

9. **Error handling in calibration** — `API_FOC_Calibrate()` returns error codes (1, 2) but the caller in `main.c` doesn't check or report them beyond the serial print inside the function itself.

10. **Commented-out field-weakening code** (`foc.c:450-456`) — Dead code for back-EMF compensation / field-weakening is left in place. The README confirms this is a work-in-progress feature.

---

## Architecture Summary

```
                    ┌─────────────┐
                    │  CAN Bus    │ ← 1ms watchdog
                    │  USB/UART   │ ← Dynamixel protocol
                    └──────┬──────┘
                           │
                    ┌──────▼──────┐
                    │  Register   │ ← EEPROM (persistent)
                    │  Table      │ ← RAM (runtime)
                    └──────┬──────┘
                           │
              ┌────────────▼────────────┐
              │   Position/Velocity     │  4 KHz
              │   PID Controllers       │  (TIM4 interrupt)
              └────────────┬────────────┘
                           │ Iq/Id setpoints
              ┌────────────▼────────────┐
              │   FOC Engine            │  16 KHz
              │   Clarke → Park → PI    │  (ADC interrupt)
              │   → Inv Park → SVM      │
              └────────────┬────────────┘
                           │ PWM duty cycles
              ┌────────────▼────────────┐
              │   3-Phase PWM (TIM1)    │
              │   → Motor Driver        │
              └─────────────────────────┘
```

---

## Supported Hardware Configurations

The `04-Configure/` directory contains pre-tuned profiles for:
- Gimbal 2204-280kv
- Gimbal HT4310-32kv
- MAD5008-240kv
- eX8108-105kv
- eX8308-130kv

Each profile includes PID gains and motor parameters optimized for the specific motor.
