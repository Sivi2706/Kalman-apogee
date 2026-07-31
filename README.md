# Kalman Apogee Detector

A sophisticated, ESP32-based flight computer designed for amateur rocketry. This system utilizes a **decoupled dual Kalman filter** architecture to fuse barometric altitude data and inertial acceleration data, providing high-precision apogee detection even in noisy environments.

## Project Structure

```
├── src/main.cpp              # Flight firmware (dual Kalman filter)
├── src/Hand_Test_Ver.cpp     # Legacy hand-test reference (fully commented out; superseded by -e handtest)
├── include/                  # User header files
├── lib/kalman_core/          # Hardware-independent Kalman core (shared with simulator)
├── test/                     # Unit test stubs
├── data/                     # Flight data CSVs + failure generator
│   ├── generate_failure_data.py  # Failure-condition data generator
│   ├── conditions.json           # Toggle failure conditions on/off
│   ├── sim_flightdata/           # Generated failure-condition flight data
│   ├── sim_cache/                # Cached simulator output (gitignored)
│   └── plots/                    # Rendered sim-vs-src graphs (gitignored)
├── tools/                    # Native simulator toolchain
│   ├── kf_sim.cpp            # C++ CSV replay harness (g++ host build)
│   ├── run_sim.py            # Build + run simulator, render plots
│   └── plot_sim.py           # Agreement graph renderer (PNG)
├── platformio.ini            # Build configuration
└── README.md                 # This file
```

## How It Works: The "Sensor Fusion Brain"

The goal of this computer is to know exactly where the rocket is in the sky, even though sensors are inherently noisy. 

A barometer (altitude) is accurate over long periods but slow to respond, while an accelerometer (motion) is incredibly fast but "noisy" and prone to drifting. Our "Sensor Fusion Brain" combines these two, using the accelerometer to **predict** where the rocket is *going* in real-time, and the barometer to **correct** that prediction when it arrives at a new altitude.

### The Two-Step Fusion Cycle

1. **Prediction (The Predictor)**: Using the accelerometer, we constantly calculate the rocket's current acceleration. Based on the laws of physics ($d = \frac{1}{2}at^2$), we *guess* where the rocket should be in the next millisecond.
2. **Correction (The Corrector)**: The barometer sends back the "real" altitude. If our physics-based guess was slightly off (due to vibration or noise), the Kalman filter automatically adjusts our position to match the barometer.
3. **Zero-Velocity Update (ZUPT)**: While on the pad, the system actively constrains velocity to zero, preventing low-frequency drift before launch.

The barometer reading is also passed through a **3-sample causal moving average** to reduce pressure sensor noise before entering the correction step.

```mermaid
graph TD
    subgraph "Filter B: The Predictor"
        ACC[BMI160 Accelerometer] --> B[Estimates Current Acceleration]
    end

    subgraph "Filter A: The Corrector"
        B -->|Acceleration Input| A[Predicts Height & Velocity]
        BAR[BMP280 Barometer] -->|Ground Truth Height| C[Corrects Prediction]
    end

    A --> STATE[Apogee Decision]
```

### Flight Phase State Machine
The system tracks the rocket through four distinct flight phases to ensure apogee detection logic only runs when appropriate (e.g., ignoring noise on the pad).

```mermaid
stateDiagram-v2
    [*] --> PAD: System Armed
    PAD --> BOOST: Net Accel > Threshold
    BOOST --> COAST: Thrust Ceased
    COAST --> DESCENT: Negative Velocity / Apogee Detected
    DESCENT --> [*]: Recovery
```

### EEPROM Flight Event Log

The system records flight-state events (phase changes, apogee detection) to flash-backed EEPROM (4096 bytes). Each event includes a timestamp, altitude, flight phase, action description, and associated SD filename with a CRC checksum for integrity. Events survive power cycles — the log is printed to serial on boot for pre-flight review.

---

## Failure-Mode Simulator

A companion toolchain lets you test how the filter reacts to abnormal flight conditions *before* flying them. `data/generate_failure_data.py` applies synthetic failure modes (chuffing, thrust loss, sensor dropout, excessive roll, …) to a clean baseline flight, and `tools/run_sim.py` replays the resulting telemetry through the **same** `lib/kalman_core` the firmware uses — timestamp by timestamp — to observe the real apogee-detection response.

The simulator is fed only the raw sensor columns (`baro_pres_pa`, `baro_temp_c`, `imu_*`); it recomputes altitude, net acceleration, and the full filter state exactly as the onboard firmware would. Each generated CSV embeds its own KF "truth" columns, which the sim carries through as `src_*` reference values.

```bash
# 1. Toggle conditions in data/conditions.json, then generate flight data
python3 data/generate_failure_data.py

# 2. Simulate every condition + render sim-vs-src agreement graphs
python3 tools/run_sim.py
#    → data/sim_cache/sim_*.csv, data/plots/sim_*.png

# One-shot: test a single condition (generates it if missing, then sims + plots)
python3 tools/run_sim.py --cond 5
```

Each plot overlays the **sim** trace (what the firmware's Kalman core computes) against the **src** trace (the generator's truth columns). Overlapping lines mean agreement; a split — e.g. a premature apogee under a thrust-loss condition — is the failure signature. Full column-by-column detail: `data/README.md`.

---

## Known Limitations and System Flaws

While the Kalman Apogee Detector is a robust prototype, it contains inherent design flaws that hobbyists must understand:

*   **The "Inertial Drift" Vulnerability**: During high-velocity flight, we disable barometric updates to avoid pressure-induced errors. This occurs when the estimated Mach exceeds 0.8 **or** when vertical velocity exceeds 272 m/s. This creates a "blind spot" where the system relies entirely on inertial sensors. If your accelerometer calibration is slightly off, the height estimate **will drift** during this phase. 
*   **Vibration-Induced Noise**: The filter's "process noise" constants are static. If your rocket’s structural vibrations differ from our test airframes, the filter may over-rely on noisy accelerometer data, causing erroneous apogee detection. We recommend rigid, central-axis mounting to mitigate this.
*   **Non-Deterministic Timing**: The system relies on precise 100Hz loop timing. We use buffer management to mitigate SD card latency, but if you add custom, blocking code (like heavy logging or slow sensor reads) to the `loop()`, you *will* cause timing jitter. This jitter directly introduces error into the Kalman filter's integration math, leading to inaccurate altitude calculations.

---

## Hardware Mapping (Wiring)

| Component | ESP32 Pin | Note |
| :--- | :--- | :--- |
| **BMI160 SDA** | GPIO 21 | I2C Data |
| **BMI160 SCL** | GPIO 22 | I2C Clock |
| **BMP280 SDA** | GPIO 21 | Shared I2C |
| **BMP280 SCL** | GPIO 22 | Shared I2C |
| **SD CLK** | GPIO 18 | SPI |
| **SD MISO** | GPIO 19 | SPI |
| **SD MOSI** | GPIO 23 | SPI |
| **SD CS** | GPIO 13 | Chip Select |

## Configuration & Thresholds

The Kalman Apogee Detector is tuned using several constants defined in `lib/kalman_core/kalman_core.h` — the same header is shared by the firmware (`src/main.cpp`) and the native simulator (`tools/kf_sim.cpp`), so a tuning change in one place affects both.

| Parameter | Default Value | Description |
| :--- | :--- | :--- |
| `BOOST_THRESH` | 15.0 m/s² | Net axial acceleration required to trigger BOOST phase. |
| `COAST_THRESH` | 3.0 m/s² | Net axial acceleration threshold for COAST transition. |
| `DESCENT_THRESH` | -2.0 m/s | Vertical velocity threshold for DESCENT transition. |
| `MIN_APOGEE_ALT_M` | 20.0 m | Minimum altitude to allow apogee detection (prevents ground noise). |
| `MIN_APOGEE_TIME_S` | 1.0 s | Minimum time in COAST before apogee can be triggered. |
| `APOGEE_CONFIRM` | 10 samples | Number of consecutive negative velocity samples required for apogee lock. |
| `MACH_DESENSE` | 0.8 | Mach threshold to disable baro updates (prevents pressure errors). |
| `BARO_SIGMA_M` | 2.0 m | Barometer measurement noise standard deviation. |
| `ACCEL_SIGMA` | 0.5 m/s² | Accelerometer measurement noise standard deviation. |
| `Q_H_SIGMA` | 0.3 | Height process noise standard deviation. |
| `Q_V_SIGMA` | 1.5 | Velocity process noise standard deviation. |
| `Q_A_PAD` | 0.5 m/s² | Acceleration process noise on pad. |
| `Q_A_BOOST` | 8.0 m/s² | Acceleration process noise during boost (high vibration). |
| `Q_A_COAST` | 1.5 m/s² | Acceleration process noise during coast. |
| `Q_A_DESCENT` | 1.0 m/s² | Acceleration process noise during descent. |
| `ADAPT_K_BOOST` | 0.08 | Adaptive baro noise scaling factor (boost). |
| `ADAPT_K_DEF` | 0.03 | Adaptive baro noise scaling factor (other phases). |
| `INNOV_GATE` | 4.0 σ | Baro innovation rejection gate (rejects outliers). |
| `V_DESENSE_MS` | 272.0 m/s | Velocity threshold to disable baro updates. |
| `BARO_MAX_ALT` | 30000.0 m | Maximum altitude for baro updates. |
| `ZUPT_NET` | 1.0 m/s² | Net acceleration threshold to activate ZUPT. |
| `ZUPT_ALT` | 1.5 m | Altitude threshold for ZUPT activation. |
| `P_H_FLOOR` | 0.01 | Height covariance floor. |
| `P_V_FLOOR` | 0.01 | Velocity covariance floor. |
| `P_A_FLOOR` | 0.05 | Acceleration covariance floor. |
| `BARO_SMOOTH_W` | 3 | Baro smoothing ring buffer size. |
| `PRE_LAUNCH_S` | 1.0 s | Calibration sampling window.

---

## Dependencies

The project uses PlatformIO's `lib_deps` for automatic dependency management:
- **Adafruit BMP280 Library** (^2.6.8)
- **Adafruit Unified Sensor** (^1.1.14)

The BMI160 accelerometer/gyroscope is accessed via direct I2C register reads (no library required). `Wire`, `SPI`, and `SD` are part of the ESP32 Arduino core framework.

## Deployment & Operational Guide

### 1. Build Configuration
The system uses `platformio.ini` for build-time configuration. If your flight computer is mounted in a non-standard orientation, adjust your `build_flags`:

*   `AXIAL_AXIS`: 0 (X), 1 (Y), or 2 (Z).
*   `AXIAL_SIGN`: +1.0f or -1.0f (depending on which way the axis points relative to the nosecone).

### 2. Hand Test Mode

A dedicated **hand-test build** is available as the `handtest` PlatformIO env. It compiles the **same** `src/main.cpp` but defines `HAND_TEST_MODE`, which swaps in deliberately lowered thresholds in `lib/kalman_core/kalman_core.h` (`BOOST_THRESH = 2.5 m/s²`, `COAST_THRESH = 0.5 m/s²`, `APOGEE_CONFIRM = 5` samples, `MIN_APOGEE_ALT_M = 0.03 m`) so the full PAD→BOOST→COAST→APOGEE sequence can be triggered by hand motion for bench testing.

```bash
pio run -e handtest -t upload    # hand-test build (HAND_TEST_MODE)
pio run -e esp32dev -t upload    # normal flight build
```

`src/Hand_Test_Ver.cpp` is a legacy fully-commented reference copy and is **not** built; the modern equivalent is the `-e handtest` env above. No source file needs editing to switch variants.

**Do not use the hand-test build for actual rocket flight** — thresholds are intentionally too sensitive.

Always perform a physical Hand Test before flight:
1. Connect the ESP32 to your computer via USB.
2. Open the Serial Monitor (115200 baud).
3. Move the rocket vertically; verify that the `axial` acceleration reading behaves as expected.
4. Check the `EEPROM` history in the serial output to ensure no lingering flight data errors exist from previous sessions.

### 3. SD Card Best Practices
*   Use high-quality, formatted SD cards (FAT32).
*   Ensure the card is inserted **before** powering on the system.
*   If the system fails to find a filename, it will indicate an SD error over serial during the boot sequence.
