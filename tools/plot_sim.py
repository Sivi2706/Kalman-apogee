#!/usr/bin/env python3
"""plot_sim.py -- render the agreement between the generated flight data and
the Kalman-core simulation.

The sim CSV produced by kf_sim embeds both the simulated (sim_*) and the
generator-truth (src_*) values, so a single CSV contains everything needed to
compare them.  This script renders a multi-panel figure:

    Altitude   | sim_kf_h_m vs src_kf_h_m (+ raw sim_baro_alt_m)
    Velocity   | sim_kf_v_ms vs src_kf_v_ms
    Accel      | sim_kf_a_ms2 vs src_kf_a_ms2
    Phase      | sim_phase vs src_phase step plot
    Residual   | sim - src for altitude and velocity

Phase-change and apogee events are drawn as vertical dashed lines, and the
title carries the apogee comparison.

Usage:
    python3 tools/plot_sim.py <sim.csv> [--out plots/foo.png] [--open]
"""

import argparse
import os
import subprocess
import sys

import numpy as np
import pandas as pd

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
PLOTS_DIR = os.path.join(ROOT, "data", "plots")

PHASE_NAMES = ["PAD", "BOOST", "COAST", "DESCENT"]
PHASE_COLORS = ["#888888", "#d62728", "#2ca02c", "#1f77b4"]

EVENT_COLORS = {
    "PAD->BOOST": "#d62728",
    "BOOST->COAST": "#2ca02c",
    "APOGEE_DETECTED": "#9467bd",
}

SIM_MARKERS = {"h": "sim_kf_h_m", "v": "sim_kf_v_ms", "a": "sim_kf_a_ms2"}
SRC_MARKERS = {"h": "src_kf_h_m", "v": "src_kf_v_ms", "a": "src_kf_a_ms2"}


def plot_sim(sim_csv, out_path, title=None):
    df = pd.read_csv(sim_csv)
    t = df["time_ms"].values / 1000.0

    events = df[df["event"].notna()]

    fig, axes = plt.subplots(5, 1, figsize=(11, 14), sharex=True)
    fig.suptitle(title or os.path.basename(sim_csv), fontsize=12)

    # 1. Altitude -----------------------------------------------------------
    ax = axes[0]
    ax.plot(t, df["sim_baro_alt_m"], color="#cccccc", lw=0.8,
            label="raw baro (sim)")
    ax.plot(t, df[SIM_MARKERS["h"]], color="#1f77b4", lw=1.2, label="KF alt (sim)")
    ax.plot(t, df[SRC_MARKERS["h"]], color="#ff7f0e", lw=1.2, ls="--",
            label="KF alt (src)")
    ax.set_ylabel("altitude (m)")
    ax.set_title("Altitude")
    ax.legend(loc="upper left", fontsize=8)

    # 2. Velocity -----------------------------------------------------------
    ax = axes[1]
    ax.plot(t, df[SIM_MARKERS["v"]], color="#1f77b4", lw=1.2, label="KF vel (sim)")
    ax.plot(t, df[SRC_MARKERS["v"]], color="#ff7f0e", lw=1.2, ls="--",
            label="KF vel (src)")
    ax.set_ylabel("velocity (m/s)")
    ax.set_title("Velocity")
    ax.legend(loc="upper left", fontsize=8)

    # 3. Accel --------------------------------------------------------------
    ax = axes[2]
    ax.plot(t, df[SIM_MARKERS["a"]], color="#1f77b4", lw=1.2, label="KF accel (sim)")
    ax.plot(t, df[SRC_MARKERS["a"]], color="#ff7f0e", lw=1.2, ls="--",
            label="KF accel (src)")
    ax.set_ylabel("accel (m/s^2)")
    ax.set_title("Acceleration")
    ax.legend(loc="upper left", fontsize=8)

    # 4. Phase --------------------------------------------------------------
    ax = axes[3]
    for ph in range(4):
        ax.axhspan(ph - 0.5, ph + 0.5, color=PHASE_COLORS[ph], alpha=0.12)
    ax.plot(t, df["sim_phase"], color="#1f77b4", lw=1.5, drawstyle="steps-post",
            label="phase (sim)")
    ax.plot(t, df["src_phase"], color="#ff7f0e", lw=1.5, ls="--",
            drawstyle="steps-post", label="phase (src)")
    ax.set_yticks(range(4))
    ax.set_yticklabels(PHASE_NAMES)
    ax.set_ylim(-0.6, 3.6)
    ax.set_title("Phase")
    ax.legend(loc="upper left", fontsize=8)

    # 5. Residual -----------------------------------------------------------
    ax = axes[4]
    ax.plot(t, df[SIM_MARKERS["h"]] - df[SRC_MARKERS["h"]],
            color="#1f77b4", lw=1.2, label="sim-src altitude (m)")
    ax.plot(t, df[SIM_MARKERS["v"]] - df[SRC_MARKERS["v"]],
            color="#d62728", lw=1.2, label="sim-src velocity (m/s)")
    ax.axhline(0.0, color="black", lw=0.6)
    ax.set_xlabel("time (s)")
    ax.set_title("Residual (sim - src)")
    ax.legend(loc="upper left", fontsize=8)

    # Event markers ---------------------------------------------------------
    for _, row in events.iterrows():
        t_ev = row["time_ms"] / 1000.0
        color = EVENT_COLORS.get(row["event"], "#333333")
        for ax in axes:
            ax.axvline(t_ev, color=color, ls=":", lw=1.0, alpha=0.8)
        axes[0].annotate(row["event"], xy=(t_ev, axes[0].get_ylim()[1]),
                         xytext=(4, -12), textcoords="offset points",
                         color=color, fontsize=7, rotation=90, va="top")

    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(out_path, dpi=120)
    plt.close(fig)
    return out_path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sim_csv", help="sim CSV (from kf_sim / run_sim.py)")
    parser.add_argument("--out", default=None,
                        help="output PNG path (default: data/plots/<basename>.png)")
    parser.add_argument("--open", action="store_true",
                        help="open the PNG with xdg-open after rendering")
    args = parser.parse_args()

    if not os.path.exists(args.sim_csv):
        print(f"ERROR: sim CSV not found: {args.sim_csv}", file=sys.stderr)
        return 1

    if args.out is None:
        os.makedirs(PLOTS_DIR, exist_ok=True)
        base = os.path.splitext(os.path.basename(args.sim_csv))[0]
        args.out = os.path.join(PLOTS_DIR, base + ".png")

    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    plot_sim(args.sim_csv, args.out)
    print(f"-> wrote {args.out}")

    if args.open:
        subprocess.run(["xdg-open", args.out], check=False)

    return 0


if __name__ == "__main__":
    sys.exit(main())
