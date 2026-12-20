# Automatic Door Drive Test Bench — EN 16005 & IEC 61508 Control Pipeline

[![Language: C99](https://shields.io)]()
[![Safety Standard: EN 16005](https://shields.io)]()
[![Architecture: HAL + FSM](https://shields.io)]()

A bare-metal C99 embedded prototype and end-to-end engineering pipeline demonstrating **model-based obstacle detection**, **Teach-In friction/backlash calibration**, and **diverse sensor redundancy** for automatic pedestrian door drives compliant with **EN 16005** and **IEC 61508**.

![Olimex Test Bench Hardware Setup](docs/images/bench_setup.jpg)
*Figure 1: Desktop test bench assembly — `OLIMEXINO-32U4` MCU, `UEXTx5` bus splitter, `MOD-MAG` (`MAG3110`) fixed on aluminum bracket, permanent magnet mounted on the moving `ROBOT-GRIP` jaw, and `USB-SERIAL-F` debug link to `A20-OLinuXino-LIME`.*

---

## 1. Project Scope, Engineering Pipeline & Stepping Hardware Philosophy

### Purpose of This Activity
The primary objective of this project is **to validate the required components, interfaces, and rapid prototyping workflow within a modern Embedded Project Management Pipeline**—moving seamlessly from safety requirements to visual state-machine design (**DRAKON**), hardware-isolated C99 firmware (**HAL**), and real-time Linux telemetry—rather than replicating a full industrial **Hardware-in-the-Loop (HIL)** test suite or production-certified hardware.

### Why "Stepping Hardware" (COTS) + Strict HAL/FSM?
To keep hands-on validation fast and cost-effective before committing to custom PCB fabrication, **Commercial Off-The-Shelf (COTS) stepping hardware** (`ATmega32U4` + hobby micro-servo + mechanical gripper) was intentionally selected. Because this stepping hardware introduces deliberate mechanical imperfections (a ~0.5 mm gear backlash at startup and increased mechanical drag at the end of the closing stroke), it provides an ideal testbed for **Model-Based Teach-In Calibration** and **Dynamic Fault Masking**.

To ensure zero lock-in to the stepping hardware, the firmware is strictly decoupled via a **C99 Function-Pointer HAL (`door_hal_t`)** and a deterministic, heap-free **Finite State Machine (FSM)**. Migrating from this bench to a production SIL 2 / PL d controller requires replacing only the low-level HAL implementation file without touching a single line of safety logic.

### Production Gap Analysis (Stepping Bench vs. Industrial SIL 2 / EN 16005 Door Controller)

| Subsystem | Stepping Test Bench (Current PoC) | Industrial Production Target (EN 16005 / IEC 61508 SIL 2) |
| :--- | :--- | :--- |
| **Main MCU** | 8-bit `ATmega32U4` (16 MHz, single-channel, no FPU) | Dual-channel lockstep or asymmetric 32-bit MCU (e.g., STM32H7 / TMS570) with MPU, ECC RAM, and external windowed Watchdog |
| **OS / Execution** | Bare-metal deterministic superloop + Timer1 ISR | Certified RTOS (SafeRTOS / Zephyr SIL) or static time-triggered cyclic executive (TTCE) |
| **Actuator & Drive** | Analog hobby servo `MS-1.3-9` (50 Hz PWM, plastic gears) | 24V/48V 3-phase BLDC motor with FOC, regenerative braking, and dual-channel quadrature/SinCos encoder |
| **Force / Pinch Sensing** | Diverse redundancy: `MAG3110` (position) + `MPU6050` (impact/gyro) + `A0` shunt | Motor phase current FOC torque observer + safety-rated active infrared curtain (EN 16005) + redundant encoder cross-check |
| **Fieldbus & HMI** | 3.3V UART (`115200 8-N-1`) + `UEXT` I2C (`100 kHz`) | Isolated **CANopen** / **RS-485** (building automation & service terminal) |
| **Firmware Updates** | `avrdude` via USB bootloader / `A20-OLinuXino-LIME` host | **Cryptographically signed OTA** (ECDSA/SHA-256), **Secure Boot**, and dual-bank A/B atomic rollback |

---

## 2. System Architecture & Hardware Implementation

### Two-Tier Industrial Topology
1. **Real-Time Safety Core (`OLIMEXINO-32U4` / Bare-Metal C99):**
   * Generates jitter-free 50 Hz servo PWM on `Timer1` (`PB5 / D9`) with configurable step-delay smoothing (`Sm: 0..50 ms/step`).
   * Manages non-volatile calibration storage (`min_us`, `max_us`, `step_delay_ms`) in internal **EEPROM** protected by magic-word integrity checks (`0xA55A`) and range interlocks.
   * Executes I2C bus discovery at boot (`100 kHz` TWI with hardware timeout protection) so missing or damaged modules (`MOD-OLED` `0x3C`, `MOD-MAG` `0x0E`, `MOD-MPU6050` `0x68`) are gracefully reported without stalling the control loop.
2. **Telemetry & Diagnostics Host (`A20-OLinuXino-LIME` / Debian Linux):**
   * Connects via a 3.3V `USB-SERIAL-F` cable directly to the `UEXT` header (`Pin 2: GND`, `Pin 3: TXD`, `Pin 4: RXD`).
   * Supports both interactive console diagnostics (`minicom`) and a native C++ **wxWidgets** multi-channel oscilloscope utility for capturing CSV traces.

![Minicom Live Telemetry Output](docs/images/minicom_console.jpg)
*Figure 2: Live `minicom` diagnostic output (`/dev/ttyUSB0`, `115200 8-N-1`) showing EEPROM calibration reload, automatic `MOD-MAG` detection (`0x0E`), and real-time magnetic field vector updates (`|M|: 13600 → 8224`) during gripper closure.*

### Critical Hardware Protections Implemented in `hal_olimexino.c`
* **UEXT Power Switch (`D8 / PB4`):** Explicitly driven `OUTPUT LOW` during `hw_init()` to enable the 3.3 V rail for UEXT sensors.
* **3.3 V I2C Bus Protection (`PD0 / PD1`):** Internal MCU pull-ups to 5 V are disabled immediately after TWI initialization; bus pull-up is strictly referenced to 3.3 V on the UEXT modules.
* **Noise & EMI Mitigation:** I2C clock is configured to `100 kHz` (`TWBR = 72`) with `5000`-cycle bus timeouts to ensure reliable operation across multiple 15 cm ribbon cables via the `UEXTx5` splitter.

---

## 3. Sensor Characterization & Expected Telemetry Waveforms

### Empirical Bench Measurements (Calibrated Stroke `1270..1790 µs`)
During initial bench characterization, silent mechanical travel without end-stop stall was established between **`1270 µs` (fully open)** and **`1790 µs` (fully closed)**:

| Operating State | PWM Pulse (`µs`) | `MAG3110` (`X, Y, Z`) | `MAG3110` Metric `\|M\|` | `MPU6050` `Gyro_Z` (LSB) | `MPU6050` `Jerk` (LSB) | `ADC A0` Shunt (`mV`) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Fully Open (`o`)** | `1270` | `+13220, -2520, -8850` | **`~24,600`** | `-22 .. -27` *(zero bias)* | `40 .. 60` *(noise floor)* | `~110 mV` *(idle)* |
| **Mid-Stroke (`c`)** | `1500` | `+7030, -1192, -5378` | **`~13,600`** | `+35 .. +65` *(cruising)* | `150 .. 400` *(normal)* | `~180 mV` *(moving)* |
| **Fully Closed (`l`)** | `1790` | `+3850, -840, -2830` | **`~7,500`** | `-24` *(stopped)* | `50` | `~210 mV` *(end drag)* |
| **Obstacle Impact** | `~1620` | Frozen plateau (`~10,200`) | **Plateau (`d\|M\|/dt ≈ 0`)** | **Rebound `-100+` → `0`** | **Spike `2,000 .. 3,000`** | **Surge `> 600 mV`** |

### Projected Multi-Channel Telemetry Profiles (Closing Cycle + Obstacle Impact)
> *Note: The waveforms below illustrate the expected multi-sensor correlation derived from our empirical bench measurements (`1270..1790 µs`). High-resolution CSV captures from the `wxWidgets` oscilloscope utility will replace these reference plots in the next iteration.*

```text
1. PWM Command (us) — Trapezoidal Velocity Profile with EN 16005 Instant Reverse
1800 |                                          [OBSTACLE!]
1620 |                                  ......./ \
1500 |                  .............../          \ (Instant Reverse to OPEN)
1270 |_________________/                           \_______________________
     0ms             150ms (Backlash)            480ms                  750ms

2. Position Metric |M| = |X|+|Y|+|Z| (MOD-MAG 0x0E) — Monotonic Gradient & Stall Plateau
24600| \
18000|  \____ (Gear backlash masked)
10200|       \___________________________/--------\ (Plateau: d|M|/dt = 0)
 7500| - - - - - - - - - - - - - - - - - - - - - - \_______________________
     0ms             150ms                       480ms                  750ms

3. Angular Velocity Gyro_Z & Accel Jerk (MOD-MPU6050 0x68, DLPF 42 Hz)
+3000|                                           ▲  Jerk Spike (2000-3000 LSB)
 +100|        /‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾|
  -25|_______/ (Zero bias ~ -25 LSB)             |  \______________________
 -120|                                           ▼  Gyro Rebound (-100+ LSB)
     0ms             150ms                       480ms                  750ms

4. Motor Current Shunt Voltage on ADC7 / Pin A0 (1.5 Ohm Shunt, 2.56V Vref)
750mV|                                          /‾‾\ (Stall > 600mV Limit)
200mV|        /‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾/    \
110mV|_______/                                       \_____________________
     0ms             150ms                       480ms                  750ms
```

---

## 4. EN 16005 & IEC 61508 Safety Logic (FSM Design)

To comply with **EN 16005** force-limitation principles (dynamic peak force $\le 150\text{ N}$, residual static force $\le 80\text{ N}$, kinetic energy $\le 1.69\text{ J}$ in low-energy mode) and **IEC 61508** diagnostic coverage, the state machine implements four deterministic mechanisms:

1. **Teach-In Calibration (`STATE_CALIBRATING`):** Measures static `Gyro_Z` zero-offset bias (`~ -25 LSB`), records unencumbered `MAG_OPEN` (`~24,600`) and `MAG_CLOSED` (`~7,500`) boundaries, and masks the known 0.5 mm mechanical gear drag in the final 3% of travel.
2. **Startup Backlash Masking (`0..150 ms`):** Ignores zero angular velocity during initial gear-tooth engagement while keeping the high-threshold impact detector active.
3. **Dual-Channel Obstacle Detection (`STATE_CLOSING` → `STATE_OBSTACLE_REVERSE`):**
