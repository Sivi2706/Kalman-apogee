# Rocket Flight Data Failure Generator

Generates synthetic failure-condition flight telemetry from a clean baseline CSV. Used to stress-test the Kalman filter apogee detection system by simulating sensor readings under 10 flight anomaly conditions.

## Structure

```
data/
  baseline.csv                  ← Your clean normal-flight CSV
  conditions.json               ← Toggle conditions on/off
  generate_failure_data.py      ← Generator script
  README.md                     ← This file
  _gen_test_baseline.py         ← [Dev] Generates a synthetic baseline.csv for testing
  _run_tests.py                 ← [Dev] Runs 4 automated test cases
```

## CSV Column Format

Expected columns in `baseline.csv` (matching the Kalman firmware's SD output):

| # | Column | Unit | Description |
|---|--------|------|-------------|
| 1 | `time_ms` | ms | Timestamp |
| 2 | `baro_alt_m` | m | Barometric altitude |
| 3 | `baro_pres_pa` | Pa | Barometric pressure |
| 4 | `baro_temp_c` | °C | Temperature |
| 5 | `imu_ax_ms2` | m/s² | Accelerometer X |
| 6 | `imu_ay_ms2` | m/s² | Accelerometer Y |
| 7 | `imu_az_ms2` | m/s² | Accelerometer Z |
| 8 | `imu_gx_dps` | °/s | Gyroscope X |
| 9 | `imu_gy_dps` | °/s | Gyroscope Y |
| 10 | `imu_gz_dps` | °/s | Gyroscope Z |
| 11 | `axial_accel_ms2` | m/s² | Axial acceleration (sign-corrected) |
| 12 | `net_accel_ms2` | m/s² | Net acceleration (debiased − 1G) |
| 13 | `kf_h_m` | m | Kalman height estimate |
| 14 | `kf_v_ms` | m/s | Kalman velocity estimate |
| 15 | `kf_a_ms2` | m/s² | Kalman acceleration estimate |
| 16 | `phase` | — | 0=PAD, 1=BOOST, 2=COAST, 3=DESCENT |
| 17 | `apogee_detected` | — | 0 or 1 |
| 18 | `apogee_h_m` | m | Apogee altitude (if detected) |
| 19 | `apogee_t_ms` | ms | Apogee timestamp (if detected) |

The script only modifies sensor columns (1–12). KF/apogee columns (13–19) are preserved as-is from the baseline.

## Configuration (`conditions.json`)

Toggle conditions by setting `"active": true` or `"active": false`. Multiple conditions can be active simultaneously — they are applied in numerical order.

```
{
  "conditions": {
    "1": { "name": "normal_flight",  "active": true  },
    "2": { "name": "chuffing",       "active": false },
    ...
  },
  "settings": {
    "baseline": "baseline.csv",
    "output_dir": "."
  }
}
```

## Condition Mutation Logic

Conditions are applied in order 1→10. Each mutates specific columns; later conditions build on earlier ones.

| # | Condition | Columns Mutated | Effect |
|---|-----------|-----------------|--------|
| 1 | normal_flight | (none) | Passthrough — exact copy of baseline |
| 2 | chuffing | `axial_accel_ms2`, `net_accel_ms2`, `imu_ax_ms2` | 3–6 random acceleration spikes (5–20 m/s²) in the pre-launch window |
| 3 | low_thrust | `axial_accel_ms2`, `net_accel_ms2`, `imu_ax_ms2` | Scales boost-phase `net_accel` by 0.35× |
| 4 | thrust_imbalance | `imu_ay_ms2`, `imu_az_ms2`, `imu_gz_dps` | Growing sinusoidal lateral force + roll during boost |
| 5 | sudden_thrust_loss | `axial_accel_ms2`, `net_accel_ms2`, `imu_ax_ms2` | Zeros all three at the midpoint of boost |
| 6 | vert_to_horiz | `net_accel_ms2`, `imu_ay_ms2`, `imu_gz_dps`, `baro_alt_m` | Decays net_accel to 0 at coast, injects lateral, caps altitude at +10% |
| 7 | excessive_roll | `imu_gz_dps`, `imu_gx_dps`, `imu_gy_dps`, `imu_ay_ms2`, `imu_az_ms2` | 120 °/s gyro Z oscillation + centripetal lateral from launch onward |
| 8 | aero_oscillation | `axial_accel_ms2`, `net_accel_ms2`, `imu_ax_ms2`, `imu_ay_ms2` | 12 Hz sinusoidal noise (±4 m/s²) centred on max-velocity window |
| 9 | structural_failure | `imu_ay_ms2`, `imu_az_ms2`, `imu_gz_dps` | Step-change of 12 m/s² lateral + 45 °/s gyro at boost midpoint, decays 0.2%/step |
| 10 | sensor_failure | All sensor columns | Randomly chooses: freeze (hold last value), drop (→0), saturation (clip ±16g), or reset (gap of zeros) |

### Conflict Behaviour

When two conditions modify the same column, the higher-numbered condition's effect is applied last. For example, if cond 3 (low_thrust) scales axial by 0.35 and cond 5 (sudden_thrust_loss) zeros it at the midpoint, the output will show: scaled values from boost start → zero from midpoint onward.

## Usage

```bash
# 1. Place your clean baseline CSV at data/baseline.csv
# 2. Edit data/conditions.json — set desired conditions to "active": true
# 3. Run:
python3 data/generate_failure_data.py
# 4. Output: data/flightdata_cond_(ids).csv
```

### Output Naming Convention

`flightdata_cond_(1+3+8).csv` means conditions 1 (normal), 3 (low_thrust), and 8 (aero_oscillation) were applied.

## Future Development

- **Visualizer**: A companion script to plot generated CSVs (net_accel, altitude, attitude) for manual validation of each failure mode.
- **Batch mode**: Generate all 2¹⁰−1 non-empty condition combinations.
- **Kalman pass-through**: Pipe generated CSV through a Python Kalman filter to auto-detect phase/apogee and compare against expected.

## Testing

```bash
python3 data/_run_tests.py
```

Runs 4 test configurations, prints pass/fail for each, and resets `conditions.json` to normal-only.
