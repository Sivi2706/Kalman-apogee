#!/usr/bin/env python3
"""
Generate failure-condition flight data from a baseline CSV.
Reads baseline.csv and conditions.json, applies active conditions in order,
writes flightdata_cond_(ids).csv.

Usage:
    python3 data/generate_failure_data.py                # use conditions.json active flags
    python3 data/generate_failure_data.py --cond 5       # override: condition 5 only
    python3 data/generate_failure_data.py --cond 1+5     # override: conditions 1 and 5
"""

import argparse
import json
import os
import sys
import math
import random
from pathlib import Path

import numpy as np
import pandas as pd

G = 9.80665

HERE = Path(__file__).parent
CONFIG_PATH = HERE / "conditions.json"


# ── helpers ──────────────────────────────────────────────────────────────

def load_config():
    with open(CONFIG_PATH) as f:
        return json.load(f)


def get_active_conditions(config):
    ids = sorted(int(k) for k, v in config["conditions"].items()
                 if v.get("active"))
    return ids


def parse_cond_override(cond_arg, config):
    """Parse a '--cond' value like '5' or '1+5' into validated condition IDs.

    Returns sorted list of ints, or raises ValueError on unknown IDs.
    """
    ids = []
    for tok in cond_arg.split("+"):
        tok = tok.strip()
        if not tok.isdigit():
            raise ValueError(f"'{tok}' is not a valid condition number")
        ids.append(int(tok))
    known = set(int(k) for k in config["conditions"])
    unknown = [i for i in ids if i not in known]
    if unknown:
        raise ValueError(f"unknown condition(s): {unknown} — valid: {sorted(known)}")
    return sorted(ids)


def save_output(df, condition_ids, output_dir):
    ids_str = "+".join(str(i) for i in condition_ids)
    filename = f"flightdata_cond_({ids_str}).csv"
    path = os.path.join(output_dir, filename)
    df.to_csv(path, index=False)
    return path


def detect_phase_transitions(t_s, net_a, v):
    """Recompute phase labels from acceleration/velocity profile.
    Returns numpy array of phase (0=PAD,1=BOOST,2=COAST,3=DESCENT).
    """
    n = len(t_s)
    phase = np.zeros(n, dtype=int)

    # Find boost entry: first time net_a exceeds 3 m/s²
    boost_start = None
    for i in range(1, n):
        if net_a[i] > 3.0 and net_a[i - 1] <= 3.0:
            boost_start = i
            break
    if boost_start is None:
        return phase

    phase[boost_start:] = 1

    # Find coast entry: net_a drops below -2 or v levels off
    coast_start = len(phase)
    for i in range(boost_start + 1, n):
        if net_a[i] < -2.0:
            coast_start = i
            break

    if coast_start < len(phase):
        phase[coast_start:] = 2

    # Find descent: v < 0
    for i in range(coast_start, n):
        if v[i] < 0:
            phase[i:] = 3
            break

    return phase


# ── Condition injectors ──────────────────────────────────────────────────
# Each takes (df: pd.DataFrame) -> pd.DataFrame
# Conditions are applied in numerical order; mutations accumulate.

def cond_1_normal(df):
    return df.copy()


def cond_2_chuffing(df):
    """Multiple acceleration spikes in the pre-launch / early ignition window."""
    df = df.copy()
    t = df["time_ms"].values / 1000.0

    # Find window: before full boost (net_accel < 10 m/s², first 2 s)
    pre_mask = (t < 2.0) & (df["net_accel_ms2"] < 10.0)
    pre_idx = np.where(pre_mask)[0]
    if len(pre_idx) < 10:
        return df

    spike_count = random.randint(3, 6)
    for _ in range(spike_count):
        idx = random.choice(pre_idx[5:-5])
        width = random.randint(2, 6)
        mag = random.uniform(5.0, 20.0)
        for di in range(-width, width + 1):
            if 0 <= idx + di < len(df):
                frac = 1.0 - abs(di) / (width + 1)
                df.loc[df.index[idx + di], "net_accel_ms2"] = mag * frac
                df.loc[df.index[idx + di], "axial_accel_ms2"] = mag * frac + G
                df.loc[df.index[idx + di], "imu_ax_ms2"] = -(mag * frac + G)

    return df


def cond_3_low_thrust(df):
    """Scale net acceleration during boost phase by ~0.35."""
    df = df.copy()
    phase = df["phase"].values
    net = df["net_accel_ms2"].values
    boost = (phase == 1)
    scale = 0.35
    net[boost] = net[boost] * scale
    df["net_accel_ms2"] = net
    df["axial_accel_ms2"] = np.where(boost, net + G, df["axial_accel_ms2"])
    df["imu_ax_ms2"] = np.where(boost, -(net + G), df["imu_ax_ms2"])
    return df


def cond_4_thrust_imbalance(df):
    """Add lateral force + rotation during boost (asymmetric thrust)."""
    df = df.copy()
    t = df["time_ms"].values / 1000.0
    phase = df["phase"].values
    boost = (phase == 1)

    if not boost.any():
        return df

    t_boost = t[boost]
    t0 = t_boost[0]
    duration = t_boost[-1] - t0
    if duration < 0.1:
        return df

    # Lateral accel grows over boost duration
    lateral_mag = 6.0 * ((t_boost - t0) / duration)
    ay = lateral_mag * np.sin(2 * np.pi * 3.0 * (t_boost - t0))
    az = lateral_mag * np.cos(2 * np.pi * 3.0 * (t_boost - t0))
    gz = 30.0 * np.sin(2 * np.pi * 2.0 * (t_boost - t0))

    idx = np.where(boost)[0]
    df.iloc[idx, df.columns.get_loc("imu_ay_ms2")] += ay
    df.iloc[idx, df.columns.get_loc("imu_az_ms2")] += az
    df.iloc[idx, df.columns.get_loc("imu_gz_dps")] += gz

    return df


def cond_5_sudden_thrust_loss(df):
    """Drop net acceleration to ~0 at the midpoint of boost."""
    df = df.copy()
    phase = df["phase"].values
    boost_idx = np.where(phase == 1)[0]
    if len(boost_idx) < 5:
        return df

    mid = boost_idx[len(boost_idx) // 2]
    # Zero out net_accel from midpoint onward
    drop_idx = boost_idx[boost_idx >= mid]
    for col in ["net_accel_ms2", "axial_accel_ms2"]:
        df.iloc[drop_idx, df.columns.get_loc(col)] = 0.0
    df.iloc[drop_idx, df.columns.get_loc("imu_ax_ms2")] = 0.0

    return df


def cond_6_vert_to_horiz(df):
    """Altitude caps early; lateral accel grows sharply at coast onset."""
    df = df.copy()
    t = df["time_ms"].values / 1000.0
    phase = df["phase"].values
    net = df["net_accel_ms2"].values

    # Find coast onset
    coast_idx = np.where(phase >= 2)[0]
    if len(coast_idx) < 5:
        return df

    coast_start = coast_idx[0]

    # From coast onward: ramp net_accel to 0 (no vertical climb),
    # inject lateral acceleration
    n_coast = len(coast_idx)
    for j, i in enumerate(coast_idx):
        frac = min(1.0, j / max(1, n_coast // 3))
        # Net accel decays to zero (no more vertical force)
        df.loc[df.index[i], "net_accel_ms2"] = net[i] * (1.0 - frac)
        df.loc[df.index[i], "axial_accel_ms2"] = df.loc[df.index[i], "net_accel_ms2"] + G
        df.loc[df.index[i], "imu_ax_ms2"] = -(df.loc[df.index[i], "net_accel_ms2"] + G)
        # Lateral grows
        lat = 15.0 * frac
        df.loc[df.index[i], "imu_ay_ms2"] += lat
        df.loc[df.index[i], "imu_gz_dps"] += 20.0 * frac

    # Cap barometric altitude at the value at coast onset + 10%
    cap = df.iloc[coast_start]["baro_alt_m"] * 1.10
    df.loc[df.index[coast_start:], "baro_alt_m"] = df.loc[
        df.index[coast_start:], "baro_alt_m"
    ].clip(upper=cap)

    return df


def cond_7_excessive_roll(df):
    """High gyro Z rotation with periodic lateral vibration."""
    df = df.copy()
    t = df["time_ms"].values / 1000.0

    # Apply rotation from launch through descent
    phase = df["phase"].values
    in_flight = phase >= 1

    df.loc[in_flight, "imu_gz_dps"] += 120.0 * np.sin(2 * np.pi * 2.0 * t[in_flight])
    df.loc[in_flight, "imu_gx_dps"] += 10.0 * np.sin(2 * np.pi * 2.5 * t[in_flight])
    df.loc[in_flight, "imu_gy_dps"] += 10.0 * np.cos(2 * np.pi * 2.5 * t[in_flight])

    # Centripetal lateral accel from roll
    df.loc[in_flight, "imu_ay_ms2"] += 3.0 * np.sin(2 * np.pi * 4.0 * t[in_flight])
    df.loc[in_flight, "imu_az_ms2"] += 3.0 * np.cos(2 * np.pi * 4.0 * t[in_flight])

    return df


def cond_8_aero_oscillation(df):
    """High-frequency small oscillations during max velocity (flutter/coning)."""
    df = df.copy()
    t = df["time_ms"].values / 1000.0
    phase = df["phase"].values

    # Find velocity peak region (mid-to-late boost)
    kf_v = df["kf_v_ms"].values
    if kf_v.max() < 1.0:
        return df

    v_max_idx = np.argmax(kf_v)
    window = 50
    start = max(0, v_max_idx - window)
    end = min(len(df), v_max_idx + window)
    osc_mask = np.zeros(len(df), dtype=bool)
    osc_mask[start:end] = True

    freq_hz = 12.0
    noise_axial = 4.0 * np.sin(2 * np.pi * freq_hz * t[osc_mask])
    noise_lat = 3.0 * np.sin(2 * np.pi * freq_hz * t[osc_mask] + 0.5)

    df.loc[osc_mask, "axial_accel_ms2"] += noise_axial
    df.loc[osc_mask, "net_accel_ms2"] += noise_axial
    df.loc[osc_mask, "imu_ax_ms2"] -= noise_axial
    df.loc[osc_mask, "imu_ay_ms2"] += noise_lat

    return df


def cond_9_structural_failure(df):
    """Sudden step-change in lateral accel — fin/body breaks."""
    df = df.copy()
    phase = df["phase"].values
    boost_idx = np.where(phase == 1)[0]
    if len(boost_idx) < 10:
        return df

    snap = boost_idx[len(boost_idx) // 2]
    step_lat = 12.0
    step_gz = 45.0

    for i in range(snap, len(df)):
        df.iloc[i, df.columns.get_loc("imu_ay_ms2")] += step_lat
        df.iloc[i, df.columns.get_loc("imu_az_ms2")] += step_lat * 0.5
        df.iloc[i, df.columns.get_loc("imu_gz_dps")] += step_gz
        # lateral accel decays slowly as rocket tumbles
        step_lat *= 0.998
        step_gz *= 0.998

    return df


def cond_10_sensor_failure(df):
    """Randomly apply one of: freeze, zero-drop, saturation, or reset-gap."""
    df = df.copy()
    t = df["time_ms"].values / 1000.0
    phase = df["phase"].values
    in_flight = phase >= 1
    if not in_flight.any():
        return df

    failure_type = random.choice(["freeze", "drop", "saturation", "reset"])

    flight_idx = np.where(in_flight)[0]
    start = flight_idx[len(flight_idx) // 3]
    end = flight_idx[-min(50, len(flight_idx) // 4)]

    cols_sensors = [
        "axial_accel_ms2", "net_accel_ms2",
        "imu_ax_ms2", "imu_ay_ms2", "imu_az_ms2",
        "imu_gx_dps", "imu_gy_dps", "imu_gz_dps",
    ]

    if failure_type == "freeze":
        for col in cols_sensors:
            val = df.iloc[start][col]
            df.iloc[start:end, df.columns.get_loc(col)] = val

    elif failure_type == "drop":
        for col in cols_sensors:
            df.iloc[start:end, df.columns.get_loc(col)] = 0.0

    elif failure_type == "saturation":
        for col in cols_sensors:
            series = df[col]
            limit = 16.0 * G if "accel" in col or "axial" in col or "imu_a" in col else 2000.0
            df.iloc[start:end, df.columns.get_loc(col)] = series.iloc[start:end].clip(
                lower=-limit, upper=limit
            ).values
        df.iloc[start:end, df.columns.get_loc("net_accel_ms2")] = 16.0 * G

    elif failure_type == "reset":
        gap_end = min(end, start + 10)
        for col in cols_sensors + ["baro_alt_m", "baro_pres_pa", "baro_temp_c"]:
            if col in df.columns:
                df.iloc[start:gap_end, df.columns.get_loc(col)] = 0.0
        df.iloc[start:gap_end, df.columns.get_loc("time_ms")] = df.iloc[start]["time_ms"]

    return df


# ── condition dispatch ───────────────────────────────────────────────────

CONDITION_MAP = {
    1: cond_1_normal,
    2: cond_2_chuffing,
    3: cond_3_low_thrust,
    4: cond_4_thrust_imbalance,
    5: cond_5_sudden_thrust_loss,
    6: cond_6_vert_to_horiz,
    7: cond_7_excessive_roll,
    8: cond_8_aero_oscillation,
    9: cond_9_structural_failure,
    10: cond_10_sensor_failure,
}


# ── main ─────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(
        description="Generate failure-condition flight data from a baseline CSV.")
    parser.add_argument("--cond", default=None,
                        help="override active conditions (e.g. '5' or '1+5'); "
                             "overrides conditions.json active flags without "
                             "modifying the file")
    args = parser.parse_args()

    config = load_config()

    if args.cond:
        try:
            active_ids = parse_cond_override(args.cond, config)
        except ValueError as e:
            print(f"ERROR: {e}", file=sys.stderr)
            sys.exit(1)
    else:
        active_ids = get_active_conditions(config)

    settings = config.get("settings", {})

    if not active_ids:
        print("No conditions active. Toggle conditions in conditions.json "
              "or pass --cond <ids>.")
        sys.exit(0)

    baseline_path = os.path.join(HERE, settings.get("baseline", "baseline_cond.csv"))
    if not os.path.exists(baseline_path):
        print(f"Baseline not found: {baseline_path}")
        sys.exit(1)

    print(f"Loading baseline: {baseline_path}")
    df = pd.read_csv(baseline_path)
    print(f"  {len(df)} rows, {len(df.columns)} columns")

    print(f"Active conditions: {active_ids}")
    print(f"  -> ", " + ".join(config["conditions"][str(i)]["name"] for i in active_ids))

    for cid in active_ids:
        name = config["conditions"][str(cid)]["name"]
        print(f"  [{cid}] Applying {name}...")
        df = CONDITION_MAP[cid](df)

    output_dir = os.path.join(HERE, settings.get("output_dir", "sim_flightdata"))
    os.makedirs(output_dir, exist_ok=True)
    out_path = save_output(df, active_ids, output_dir)
    print(f"Written {len(df)} rows to {out_path}")


if __name__ == "__main__":
    main()
