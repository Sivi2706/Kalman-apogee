#!/usr/bin/env python3
"""run_sim.py -- compile and run the Kalman-core CSV simulator, then plot.

Replays flight-data CSVs through the hardware-independent Kalman core, writes
the raw sim CSVs to data/sim_cache/, and renders an agreement plot for each to
data/plots/.

Usage:
    python3 tools/run_sim.py                                # all conditions + plot each
    python3 tools/run_sim.py --cond 5                       # generate (if missing) + sim + plot cond 5
    python3 tools/run_sim.py --cond 1+5                     # combined conditions
    python3 tools/run_sim.py --input foo.csv                # single file + plot
    python3 tools/run_sim.py --plot-only foo_sim.csv        # plot from cache only
    python3 tools/run_sim.py --no-plot                      # run + cache, no plot
    python3 tools/run_sim.py --rebuild                      # force recompile
"""

import argparse
import glob
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
KALMAN_CORE = os.path.join(ROOT, "lib", "kalman_core")
KF_SIM_SRC = os.path.join(HERE, "kf_sim.cpp")
KF_SIM_BIN = os.path.join(HERE, "kf_sim")
DATA_DIR = os.path.join(ROOT, "data")
SIM_CACHE = os.path.join(DATA_DIR, "sim_cache")
FLIGHTDATA_DIR = os.path.join(DATA_DIR, "sim_flightdata")
PLOTTER = os.path.join(HERE, "plot_sim.py")
GENERATOR = os.path.join(DATA_DIR, "generate_failure_data.py")

KNOWN_CONDITIONS = set(range(1, 11))


def compile_harness():
    cmd = [
        "g++", "-O2", "-std=c++17",
        "-I", KALMAN_CORE,
        KF_SIM_SRC,
        os.path.join(KALMAN_CORE, "kalman_core.cpp"),
        "-o", KF_SIM_BIN,
    ]
    print("+", " ".join(cmd))
    subprocess.run(cmd, check=True)


def run_one(csv_path):
    base = os.path.basename(csv_path)
    out_path = os.path.join(SIM_CACHE, "sim_" + base)
    cmd = [KF_SIM_BIN, csv_path, out_path]
    print("+", " ".join(cmd))
    proc = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                          text=True)
    if proc.stdout:
        print(proc.stdout)
    if proc.returncode != 0:
        print(f"ERROR: kf_sim failed on {csv_path}", file=sys.stderr)
        return None
    return out_path


def plot_one(sim_csv):
    cmd = [sys.executable, PLOTTER, sim_csv]
    print("+", " ".join(cmd))
    proc = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                          text=True)
    if proc.stdout:
        print(proc.stdout)
    if proc.returncode != 0:
        print(f"ERROR: plot_sim failed on {sim_csv}", file=sys.stderr)
        return False
    return True


def parse_cond(cond_arg):
    """Parse '--cond' value like '5' or '1+5' into validated condition IDs."""
    ids = []
    for tok in cond_arg.split("+"):
        tok = tok.strip()
        if not tok.isdigit():
            raise ValueError(f"'{tok}' is not a valid condition number")
        ids.append(int(tok))
    unknown = [i for i in ids if i not in KNOWN_CONDITIONS]
    if unknown:
        raise ValueError(f"unknown condition(s): {unknown} — "
                         f"valid: {sorted(KNOWN_CONDITIONS)}")
    return sorted(ids)


def resolve_cond_csv(cond_arg):
    """Return the flightdata CSV for --cond, generating it only if missing."""
    ids = parse_cond(cond_arg)
    ids_str = "+".join(str(i) for i in ids)
    csv_path = os.path.join(FLIGHTDATA_DIR, f"flightdata_cond_({ids_str}).csv")

    if os.path.exists(csv_path):
        print(f"using existing {csv_path}")
        return csv_path

    cmd = [sys.executable, GENERATOR, "--cond", ids_str]
    print("+", " ".join(cmd))
    subprocess.run(cmd, check=True)
    if not os.path.exists(csv_path):
        print(f"ERROR: generator did not produce {csv_path}", file=sys.stderr)
        return None
    return csv_path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", default=None,
                        help="single CSV to process (default: glob data/sim_flightdata/flightdata_cond_*.csv + baseline_cond.csv)")
    parser.add_argument("--plot-only", default=None,
                        help="plot an existing sim CSV from data/sim_cache/ without re-running the harness")
    parser.add_argument("--cond", default=None,
                        help="condition set to test, e.g. 5 or 1+5; generates the "
                             "flightdata CSV in data/sim_flightdata/ if missing, "
                             "then sims + plots")
    parser.add_argument("--no-plot", action="store_true",
                        help="run the sim and cache the CSV but skip plotting")
    parser.add_argument("--rebuild", action="store_true",
                        help="force recompilation of kf_sim")
    args = parser.parse_args()

    if args.plot_only:
        sim_csv = args.plot_only
        if not os.path.isabs(sim_csv):
            sim_csv = os.path.join(SIM_CACHE, os.path.basename(sim_csv))
        if not os.path.exists(sim_csv):
            print(f"ERROR: cached sim CSV not found: {sim_csv}", file=sys.stderr)
            print("Run the sim first, e.g. "
                  "python3 tools/run_sim.py --input data/sim_flightdata/flightdata_cond_(1).csv",
                  file=sys.stderr)
            return 1
        return 0 if plot_one(sim_csv) else 1

    if args.rebuild or not os.path.exists(KF_SIM_BIN):
        compile_harness()

    inputs = []
    if args.cond:
        try:
            cond_csv = resolve_cond_csv(args.cond)
        except ValueError as e:
            print(f"ERROR: {e}", file=sys.stderr)
            return 1
        if cond_csv is None:
            return 1
        inputs = [cond_csv]
    elif args.input:
        if not os.path.isabs(args.input):
            args.input = os.path.join(ROOT, args.input)
        if not os.path.exists(args.input):
            print(f"ERROR: input not found: {args.input}", file=sys.stderr)
            return 1
        inputs = [args.input]
    else:
        inputs = sorted(glob.glob(os.path.join(FLIGHTDATA_DIR, "flightdata_cond_*.csv")))
        baseline = os.path.join(DATA_DIR, "baseline_cond.csv")
        if os.path.exists(baseline):
            inputs.append(baseline)

    if not inputs:
        print("No input CSVs found.", file=sys.stderr)
        return 1

    os.makedirs(SIM_CACHE, exist_ok=True)

    ok = True
    sims = []
    for csv_path in inputs:
        out_path = run_one(csv_path)
        if out_path is None:
            ok = False
        else:
            sims.append(out_path)

    if not args.no_plot:
        for sim_csv in sims:
            if not plot_one(sim_csv):
                ok = False
    else:
        print(f"cached {len(sims)} sim CSV(s) in {SIM_CACHE}")

    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
