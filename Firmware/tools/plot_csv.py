#!/usr/bin/env python3
"""Plot a CSV trace from the simulation or from the car's telemetry.

Usage:
    ./build/host/sim --csv N > file.csv     # CSV trace of scenario N
    python3 tools/plot_csv.py file.csv X_COL Y_COL [Y_COL ...]

Example (scenario 3 = U-turn R500):
    ./build/host/sim --csv 3 > uturn.csv && python3 tools/plot_csv.py uturn.csv s_m err_mm u

Sim columns: t, s_m, err_mm, pos, u, duty_l, duty_r
"""
import csv
import sys

import matplotlib.pyplot as plt

def main() -> int:
    if len(sys.argv) < 4:
        print(__doc__)
        return 1
    path, x_col, y_cols = sys.argv[1], sys.argv[2], sys.argv[3:]

    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        print("empty file")
        return 1
    missing = [c for c in [x_col, *y_cols] if c not in rows[0]]
    if missing:
        print(f"unknown column(s): {missing}; available: {list(rows[0])}")
        return 1

    x =[float(r[x_col]) for r in rows]
    for col in y_cols:
        plt.plot(x, [float(r[col]) for r in rows], label = col)
    plt.xlabel(x_col)
    plt.grid(True)
    plt.legend()
    plt.title(path)
    plt.show()
    return 0
if __name__ == "__main__":
    sys.exit(main())
