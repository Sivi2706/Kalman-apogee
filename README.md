# Kalman Apogee Detector

A sophisticated, ESP32-based flight computer designed for amateur rocketry. This system utilizes a **decoupled dual Kalman filter** architecture to fuse barometric altitude data and inertial acceleration data, providing high-precision apogee detection even in noisy environments.

## How It Works: The "Sensor Fusion Brain"

The goal of this computer is to know exactly where the rocket is in the sky, even though sensors are inherently noisy. 

A barometer (altitude) is accurate over long periods but slow to respond, while an accelerometer (motion) is incredibly fast but "noisy" and prone to drifting. Our "Sensor Fusion Brain" combines these two, using the accelerometer to **predict** where the rocket is *going* in real-time, and the barometer to **correct** that prediction when it arrives at a new altitude.

### The Two-Step Fusion Cycle

1. **Prediction (The Predictor)**: Using the accelerometer, we constantly calculate the rocket's current acceleration. Based on the laws of physics ($d = \frac{1}{2}at^2$), we *guess* where the rocket should be in the next millisecond.
2. **Correction (The Corrector)**: The barometer sends back the "real" altitude. If our physics-based guess was slightly off (due to vibration or noise), the Kalman filter automatically adjusts our position to match the barometer.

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

---

## Known Limitations and System Flaws

While the Kalman Apogee Detector is a robust prototype, it contains inherent design flaws that hobbyists must understand:

*   **The "Inertial Drift" Vulnerability**: During high-velocity flight, we disable barometric updates to avoid pressure-induced errors. This creates a "blind spot" where the system relies entirely on inertial sensors. If your accelerometer calibration is slightly off, the height estimate **will drift** during this phase. 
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

The Kalman Apogee Detector is tuned using several constants defined in `src/main.cpp`. These values balance sensor noise against responsiveness.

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

*Note: The Kalman process noise constants (`Q_A_PAD`, `Q_A_BOOST`, etc.) are also defined in `src/main.cpp` and can be adjusted if your airframe has significantly higher or lower vibration profiles.*

---

## Deployment & Operational Guide

### 1. Build Configuration
The system uses `platformio.ini` for build-time configuration. If your flight computer is mounted in a non-standard orientation, adjust your `build_flags`:

*   `AXIAL_AXIS`: 0 (X), 1 (Y), or 2 (Z).
*   `AXIAL_SIGN`: +1.0f or -1.0f (depending on which way the axis points relative to the nosecone).

### 2. Pre-Flight "Hand Test"
Always perform a "Hand Test" before flight:
1. Connect the ESP32 to your computer via USB.
2. Open the Serial Monitor (115200 baud).
3. Move the rocket vertically; verify that the `axial` acceleration reading behaves as expected.
4. Check the `EEPROM` history in the serial output to ensure no lingering flight data errors exist from previous sessions.

### 3. SD Card Best Practices
*   Use high-quality, formatted SD cards (FAT32).
*   Ensure the card is inserted **before** powering on the system.
*   If the system fails to find a filename, it will indicate an SD error over serial during the boot sequence.
