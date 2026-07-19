#!/usr/bin/env python3
"""Generate a realistic normal flight baseline CSV for testing."""
import csv
import math
import os

G = 9.80665
DT = 0.01
FS = 100

def compute_flight_profile():
    rows = []
    t = 0.0
    phase = 0

    # --- Pad: 0-0.5s (50 rows) ---
    while t < 0.5:
        net_a = 0.0
        axial = G
        imu_ax = -axial  # AXIAL_SIGN = -1
        imu_ay = 0.0
        imu_az = 0.0
        gx = gy = gz = 0.0
        yield (t, net_a, axial, imu_ax, imu_ay, imu_az, gx, gy, gz, phase, 0)
        t += DT

    # --- Ignition ramp: 0.5-1.0s (50 rows) ---
    ramp_start = t
    while t < 1.0:
        frac = (t - ramp_start) / 0.5
        net_a = 25.0 * frac
        axial = net_a + G
        imu_ax = -axial
        imu_ay = 0.0
        imu_az = 0.0
        gx = gy = gz = 0.0
        yield (t, net_a, axial, imu_ax, imu_ay, imu_az, gx, gy, gz, 1, 0)
        t += DT

    # --- Boost: 1.0-2.5s (150 rows) ---
    boost_start = t
    while t < 2.5:
        frac = (t - boost_start) / 1.5
        net_a = 25.0 - 20.0 * frac  # 25 down to 5
        axial = net_a + G
        imu_ax = -axial
        imu_ay = 0.0
        imu_az = 0.0
        gx = gy = gz = 0.0
        yield (t, net_a, axial, imu_ax, imu_ay, imu_az, gx, gy, gz, 1, 0)
        t += DT

    # --- Burnout: 2.5-2.8s (30 rows) ---
    burn_start = t
    while t < 2.8:
        frac = (t - burn_start) / 0.3
        net_a = 5.0 - 14.81 * frac  # 5 down to -9.81
        axial = net_a + G
        imu_ax = -axial
        imu_ay = 0.0
        imu_az = 0.0
        gx = gy = gz = 0.0
        yield (t, net_a, axial, imu_ax, imu_ay, imu_az, gx, gy, gz, 2, 0)
        t += DT

    # --- Coast: 2.8-8.0s (520 rows) ---
    coast_start = t
    while t < 8.0:
        frac = (t - coast_start) / 5.2
        drag = 1.5 * (1.0 - frac)  # drag decreases as speed drops
        net_a = -(G - drag)
        axial = net_a + G + 0.1 * math.sin(2 * math.pi * 2 * t)
        imu_ax = -axial
        imu_ay = 0.02 * math.sin(2 * math.pi * 1.5 * t)
        imu_az = 0.02 * math.cos(2 * math.pi * 1.5 * t)
        gx = 0.1 * math.sin(2 * math.pi * 1 * t)
        gy = 0.1 * math.cos(2 * math.pi * 1 * t)
        gz = 0.0
        yield (t, net_a, axial, imu_ax, imu_ay, imu_az, gx, gy, gz, 2, 0)
        t += DT

    # --- Apogee detection zone ---
    # The filter crosses v<0 around here

    # --- Descent: 8.0-15.0s (700 rows) ---
    while t < 15.0:
        net_a = -9.0  # slightly less than G due to parachute drag
        axial = net_a + G
        imu_ax = -axial
        imu_ay = 0.5 * math.sin(2 * math.pi * 0.3 * t)
        imu_az = 0.5 * math.cos(2 * math.pi * 0.3 * t)
        gx = 2.0 * math.sin(2 * math.pi * 0.5 * t)
        gy = 2.0 * math.cos(2 * math.pi * 0.5 * t)
        gz = 1.0 * math.sin(2 * math.pi * 1.0 * t)
        yield (t, net_a, axial, imu_ax, imu_ay, imu_az, gx, gy, gz, 3, 0)
        t += DT


def integrate_flight(rows):
    """Integrate velocity and altitude from net acceleration; compute baro altitude."""
    v = 0.0
    h = 0.0
    results = []
    for (t, net_a, axial, imu_ax, imu_ay, imu_az, gx, gy, gz, phase, _) in rows:
        v += net_a * DT
        h += v * DT
        if h < 0:
            h = 0.0
            v = 0.0

        baro_alt = h + 0.1 * math.sin(2 * math.pi * 0.05 * t)
        pres_pa = 101325.0 * math.pow(1.0 - baro_alt / 44330.0, 1.0 / 0.1903) if baro_alt < 30000 else 0
        temp_c = 25.0 - 0.0065 * baro_alt
        kf_h = h
        kf_v = v
        kf_a = net_a
        apogee_detected = 0
        if phase == 2 and v < -0.5:
            apogee_detected = 1
        results.append((t, baro_alt, pres_pa, temp_c,
                        imu_ax, imu_ay, imu_az,
                        gx, gy, gz,
                        axial, net_a,
                        kf_h, kf_v, kf_a,
                        phase,
                        apogee_detected, h if apogee_detected else 0.0, t if apogee_detected else 0))
    return results


def write_csv(results, path):
    header = [
        "time_ms", "baro_alt_m", "baro_pres_pa", "baro_temp_c",
        "imu_ax_ms2", "imu_ay_ms2", "imu_az_ms2",
        "imu_gx_dps", "imu_gy_dps", "imu_gz_dps",
        "axial_accel_ms2", "net_accel_ms2",
        "kf_h_m", "kf_v_ms", "kf_a_ms2",
        "phase",
        "apogee_detected", "apogee_h_m", "apogee_t_ms"
    ]
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        for r in results:
            w.writerow([f"{r[0]*1000:.1f}", f"{r[1]:.3f}", f"{r[2]:.2f}", f"{r[3]:.2f}",
                        f"{r[4]:.4f}", f"{r[5]:.4f}", f"{r[6]:.4f}",
                        f"{r[7]:.3f}", f"{r[8]:.3f}", f"{r[9]:.3f}",
                        f"{r[10]:.4f}", f"{r[11]:.4f}",
                        f"{r[12]:.3f}", f"{r[13]:.3f}", f"{r[14]:.3f}",
                        f"{r[15]:d}",
                        f"{r[16]:d}", f"{r[17]:.3f}", f"{r[18]:.0f}"])


if __name__ == "__main__":
    out = os.path.join(os.path.dirname(__file__), "baseline.csv")
    profile = list(compute_flight_profile())
    results = integrate_flight(profile)
    write_csv(results, out)
    print(f"Written {len(results)} rows to {out}")
