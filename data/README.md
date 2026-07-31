# Rocket Flight Data Failure Generator + Kalman Simulator

Generates synthetic failure-condition flight telemetry from a clean baseline CSV, then replays it through the **actual Kalman filter firmware logic** (timestamp by timestamp) to observe how the apogee detector responds to each failure mode.

## Structure

```
data/
  baseline_cond.csv             ← Clean normal-flight CSV (rawtest-derived)
  rawtest_rocket_data.csv       ← Original raw test flight telemetry
  conditions.json               ← Toggle conditions on/off
  generate_failure_data.py      ← Generator script
  README.md                     ← This file
  sim_flightdata/                 ← Generated failure-condition flight data
  sim_cache/                      ← Cached simulator output (gitignored)
  plots/                          ← Rendered agreement graphs (gitignored)

tools/
  kf_sim.cpp                    ← Native C++ simulator (g++ host build)
  run_sim.py                    ← Build + run the simulator over generated CSVs
  plot_sim.py                   ← Render sim-vs-src agreement graphs (PNG)

lib/kalman_core/
  kalman_core.h                 ← Hardware-independent Kalman core (API)
  kalman_core.cpp               ← Filter/phase/apogee logic (used by simulator)

src/main.cpp                    ← Firmware — inline filter logic (source of truth for tuning)
```

## CSV Column Format

Expected columns in `baseline_cond.csv` (matching the Kalman firmware's SD output):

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

The generator only modifies sensor columns (1–12). KF/apogee columns (13–19) are preserved as-is from the baseline and become the `src_*` reference in the simulator output.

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
    "baseline": "baseline_cond.csv",
    "output_dir": "sim_flightdata"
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

---

# Kalman Simulator

The simulator (`tools/run_sim.py` → `tools/kf_sim.cpp` → `lib/kalman_core`) answers one question per failure condition:

> **If this flight data was logged by the real firmware, what would the Kalman filter do?**

It runs the **same filter logic** that `src/main.cpp` runs on the ESP32, fed one CSV row per 10 ms step, and records the filter's observed state at every timestamp.

## Why a separate core?

`src/main.cpp` contains hardware calls (`bmp.readPressure()`, `bmi160_read()`, SD/EEPROM/Serial) alongside the inline filter logic. For the simulator, that logic was extracted verbatim into `lib/kalman_core/kalman_core.cpp`:

- The simulator (`tools/kf_sim.cpp`) links `kalman_core`; the firmware keeps its own inline copy in `src/main.cpp`.
- `main.cpp` reads real sensors → runs the filter inline; the simulator reads a CSV row → calls `kalman_core::step()`.
- The core was extracted so the sim mirrors the firmware exactly — keep the two in sync when tuning filter logic.

## What is injected vs. recomputed

| | Injected (from CSV row) | Recomputed by the core (like the firmware) |
|---|---|---|
| Barometer | `baro_pres_pa`, `baro_temp_c` | `baro_alt` via ISA: `44330·(1−(p/p_ground)^0.1903)`, then a causal 3-sample moving average |
| IMU | `imu_ax/ay/az` (m/s²), `imu_gx/gy/gz` (°/s) | `axial_accel = AXIAL_SIGN · imu.<AXIAL_AXIS>`; `net_accel = axial − bias − 1G` |
| Reference | `kf_h_m`, `kf_v_ms`, `kf_a_ms2`, `phase`, apogee columns | kept untouched and written as `src_*` columns for comparison |

So the filter is **never fed** the baseline's KF output — it computes everything from raw sensor columns, exactly as the onboard firmware would.

## Calibration (mirrors `setup()`)

The firmware calibrates for `PRE_LAUNCH_S` = 1 s while the rocket sits on the pad: it averages baro pressure (→ `ground_pressure_pa`) and axial acceleration (→ `accel_bias_axial = mean_axial − G`).

The simulator does the same over the **leading PAD rows** (`src_phase == 0`), capped at 100 samples (≈ 1 s @ 100 Hz). This deliberately keeps boost samples out of the bias — averaging boost readings would skew `net_accel` for the entire flight.

## Step-by-step core logic (one CSV row)

`kalman_core::step(sample, dt, t_ms)` replicates `loop()` in order:

1. **Baro altitude** — `pressure_to_alt(pres)` then `baro_smooth_push` (3-sample causal average).
2. **Net acceleration** — `axial = AXIAL_SIGN·imu_axis`, `net = axial − bias − G`.
3. **Approx Mach** — `|kf_v| / 340.3` (used to gate baro updates).
4. **Phase state machine**:
   - `PAD → BOOST` when `net_accel > 15 m/s²` (`BOOST_THRESH`)
   - `BOOST → COAST` when `net_accel < 3 m/s²` (`COAST_THRESH`)
   - `COAST → DESCENT` when `kf_v < −2 m/s` (`DESCENT_THRESH`)
5. **Filter B** (scalar acceleration estimate): random-walk predict with phase-dependent process noise (`Q_A_PAD/BOOST/COAST/DESCENT`), scalar Kalman update with `R_a = 0.5²`.
6. **Filter A predict** — `[h, v]` advanced with `a = xB_a`: `h += v·dt + ½a·dt²`, `v += a·dt`; covariance propagated with `F·P·Fᵀ + Q`.
7. **ZUPT** (on pad only, `|net|<1` and `h<1.5`): virtual velocity-0 measurement to kill drift.
8. **Baro update** (conditional): skipped when `Mach ≥ 0.8`, `|v| ≥ 272 m/s`, or `h ≥ 30000 m`. Measurement noise is adaptive: `R = 2.0²·(1 + k·|net|)` with `k = 0.08` in boost, else `0.03`. An **innovation gate** rejects corrections when `|baro − h| > 4σ` (prevents baro outliers from yanking the state).
9. **Apogee detection**: allowed only in `COAST`, with `h > 20 m` and `t > 1 s`. When `kf_v < 0` for `APOGEE_CONFIRM` (10) consecutive samples → apogee locked: record `apogee_h`, `apogee_t`, force phase to `DESCENT`.

The returned `StepResult` exposes per-step `baro_alt`, `axial/net`, `approx_mach`, `baro_ok`, and flags `phase_changed` / `apogee_new` so the caller (firmware or sim) can log events.

## Simulator output (`sim_cache/sim_<name>.csv`)

| Column | Meaning |
|---|---|
| `time_ms` | Input timestamp |
| `sim_baro_alt_m`, `sim_axial_accel_ms2`, `sim_net_accel_ms2` | Values the filter *saw* this step |
| `sim_kf_h_m`, `sim_kf_v_ms`, `sim_kf_a_ms2` | Filter state **after** this step |
| `sim_phase` | Firmware phase after this step |
| `sim_apogee_detected/h_m/t_ms` | Apogee as detected by the **firmware logic** |
| `src_kf_h_m`, `src_kf_v_ms`, `src_kf_a_ms2` | Baseline KF columns (reference) |
| `src_phase`, `src_apogee_*` | Baseline phase/apogee (reference) |
| `event` | `PAD->BOOST` / `BOOST->COAST` / `APOGEE_DETECTED` / empty |

Reading the summary: `sim_apogee` is what the firmware would report; `src_apogee` is the baseline's own apogee. A failure condition (e.g. cond 5 sudden_thrust_loss) shows the firmware detecting a **premature apogee** — `sim apogee h=25 m t=3.65 s` vs normal `h=85 m t=6.09 s`.

> Note: `max |sim_kf_h − src_kf_h|` is dominated by the descent, where the baseline's own KF clamps to ground while the firmware (correctly, per its logic) keeps integrating the modelled −1 G free-fall. The apogee figures are the meaningful comparison.

## Usage

```bash
# 1. Generate failure-condition data (toggle conditions.json first)
python3 data/generate_failure_data.py        # → data/sim_flightdata/flightdata_cond_(ids).csv

# 2. Simulate every generated flight + the baseline, then plot each
python3 tools/run_sim.py                     # → data/sim_cache/sim_*.csv + data/plots/*.png

# Single file → run + plot:
python3 tools/run_sim.py --input 'data/sim_flightdata/flightdata_cond_(1+5).csv'

# Condition shortcut → generate (if missing) + sim + plot, e.g. cond 5 or 1+5:
python3 tools/run_sim.py --cond 5
python3 tools/run_sim.py --cond 1+5

# Just re-render the graph from a cached sim CSV (no re-run):
python3 tools/run_sim.py --plot-only sim_flightdata_cond_(1).csv

# Run + cache only, no graph; or plot standalone:
python3 tools/run_sim.py --no-plot
python3 tools/plot_sim.py data/sim_cache/sim_flightdata_cond_(1).csv [--open]

# Raw per-row telemetry (bypasses the cache):
tools/kf_sim 'data/sim_flightdata/flightdata_cond_(1+5).csv' /tmp/out.csv --verbose
```

`run_sim.py` auto-compiles `tools/kf_sim` with `g++` on first run (`--rebuild` forces it). Sim CSVs are written to `data/sim_cache/` and graphs to `data/plots/` (both gitignored); nothing is dumped to stdout except the concise phase-change/apogee summary. The ESP32 build is unchanged (`pio run` in the project root) — it now pulls the same `lib/kalman_core`.

`--cond <n>` (or `1+5`) is a one-shot shortcut: it reuses `data/sim_flightdata/flightdata_cond_(<n>).csv` when it already exists, otherwise invokes the generator with `--cond` (leaving `conditions.json` untouched), then sims and plots that single condition.

### Agreement graph (`plot_sim.py`)

Each graph is a 5-panel figure from a single cached sim CSV (the sim CSV already embeds the generator truth as `src_*`):

- **Altitude / Velocity / Acceleration**: `sim_*` (solid blue) overlaid with `src_*` (dashed orange) — where they overlap is agreement, where they split is divergence.
- **Phase**: step plots of `sim_phase` vs `src_phase` (PAD/BOOST/COAST/DESCENT).
- **Residual**: `sim − src` for altitude and velocity, exposing drift quantitatively.
- Vertical dotted lines mark `PAD->BOOST`, `BOOST->COAST`, and `APOGEE_DETECTED` events; the title compares apogee `sim` vs `src` (h, t).

### Output Naming Convention

`flightdata_cond_(1+3+8).csv` means conditions 1 (normal), 3 (low_thrust), and 8 (aero_oscillation) were applied. Sim output mirrors it: `data/sim_cache/sim_flightdata_cond_(1+3+8).csv`.

## Future Development

- **Batch analysis**: scripted comparison of apogee `sim` vs `src` across all conditions (e.g. a table of premature-detection results).
