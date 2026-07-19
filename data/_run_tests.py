#!/usr/bin/env python3
"""Run automated tests of generate_failure_data.py with various condition sets."""
import json
import os
import sys
import shutil
import subprocess
from pathlib import Path

HERE = Path(__file__).parent
CONFIG_PATH = HERE / "conditions.json"
GENERATOR = HERE / "generate_failure_data.py"

# Test cases: list of (name, active_condition_ids)
TESTS = [
    ("normal_only",           [1]),
    ("chuffing_low_thrust",   [2, 3]),
    ("chuffing_imbalance_roll", [2, 4, 7]),
    ("all_conditions",        [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]),
]

PASS = 0
FAIL = 0


def set_conditions(active_ids):
    with open(CONFIG_PATH) as f:
        config = json.load(f)
    for k in config["conditions"]:
        config["conditions"][k]["active"] = int(k) in active_ids
    with open(CONFIG_PATH, "w") as f:
        json.dump(config, f, indent=2)


def run_test(name, active_ids):
    global PASS, FAIL
    print(f"\n{'='*60}")
    print(f"TEST: {name}")
    print(f"  Conditions: {active_ids}")
    print(f"{'='*60}")

    set_conditions(active_ids)

    result = subprocess.run(
        [sys.executable, str(GENERATOR)],
        capture_output=True, text=True, cwd=HERE
    )
    print(result.stdout)
    if result.stderr:
        print(f"STDERR: {result.stderr}")

    if result.returncode != 0:
        print(f"  ✗ FAILED (exit code {result.returncode})")
        FAIL += 1
        return

    # Verify output file exists
    ids_str = "+".join(str(i) for i in active_ids)
    expected = HERE / f"flightdata_cond_({ids_str}).csv"
    if expected.exists():
        lines = len(open(expected).readlines())
        print(f"  ✓ Output: {expected.name} ({lines} lines)")
        PASS += 1
    else:
        print(f"  ✗ Output not found: expected {expected.name}")
        FAIL += 1


def cleanup():
    for f in HERE.glob("flightdata_cond_*.csv"):
        f.unlink()


if __name__ == "__main__":
    print("Generating failure-data test suite\n")
    cleanup()

    for name, ids in TESTS:
        run_test(name, ids)

    print(f"\n{'='*60}")
    print(f"RESULTS: {PASS} passed, {FAIL} failed out of {len(TESTS)}")
    print(f"{'='*60}")

    # Reset to default (cond 1 only)
    set_conditions([1])

    sys.exit(0 if FAIL == 0 else 1)
