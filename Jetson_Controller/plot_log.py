#!/usr/bin/env python3
"""
Plots a drive_controller.py --csv telemetry log: pedals, PWM duty and encoder RPM on a
shared time axis, with non-RUN ECU states shaded. Needs matplotlib (not the controller).

  python3 plot_log.py logs/drive_20261209_140000.csv            # writes <csv>.png
  python3 plot_log.py logs/a.csv --show                          # also open a window
  python3 plot_log.py logs/a.csv --t0 5 --t1 15 -o step.png      # zoom into 5..15 s
"""

from __future__ import annotations

import argparse
import csv
import os
import sys
from typing import Dict, List


def load_log(path: str) -> Dict[str, List]:
    cols: Dict[str, List] = {}
    with open(path, newline="", encoding="ascii") as f:
        for row in csv.DictReader(f):
            for key, val in row.items():
                if key in ("ecu", "profile"):
                    cols.setdefault(key, []).append(val)
                else:
                    cols.setdefault(key, []).append(float(val))
    if not cols.get("t_s"):
        raise ValueError(f"{path}: no data rows")
    return cols


def _ecu_spans(t: List[float], ecu: List[str]):
    """Yields (start, end, state) for consecutive runs of the same non-RUN state."""
    start = 0
    for i in range(1, len(t) + 1):
        if i == len(t) or ecu[i] != ecu[start]:
            if ecu[start] != "RUN":
                end = t[i] if i < len(t) else t[-1]
                yield t[start], end, ecu[start]
            start = i


def main() -> None:
    ap = argparse.ArgumentParser(description="Plot a drive_controller.py --csv log")
    ap.add_argument("csv", help="CSV log written by drive_controller.py --csv")
    ap.add_argument("-o", "--output", help="PNG path (default: <csv>.png)")
    ap.add_argument("--show", action="store_true", help="Also open an interactive window")
    ap.add_argument("--t0", type=float, default=None, help="Start time [s]")
    ap.add_argument("--t1", type=float, default=None, help="End time [s]")
    args = ap.parse_args()

    try:
        import matplotlib
        if not args.show:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("[ERROR] matplotlib is required: python3 -m pip install --user matplotlib",
              file=sys.stderr)
        sys.exit(1)

    d = load_log(args.csv)
    t = d["t_s"]

    fig, (ax_ped, ax_pwm, ax_rpm) = plt.subplots(3, 1, sharex=True, figsize=(11, 7.5))
    fig.suptitle(os.path.basename(args.csv))

    ax_ped.plot(t, d["accel"], label="accel", color="tab:green")
    ax_ped.plot(t, d["brake"], label="brake", color="tab:red")
    ax_ped.set_ylabel("pedal [‰]")
    ax_ped.set_ylim(-50, 1050)

    ax_pwm.plot(t, d["pwm_pct"], label="PWM duty", color="tab:orange", drawstyle="steps-post")
    ax_pwm.set_ylabel("PWM [%]")

    if "target_rpm" in d and any(d["target_rpm"]):
        ax_rpm.plot(t, d["target_rpm"], label="target RPM (PI)", color="black",
                    linestyle="--", linewidth=1.0)
    ax_rpm.plot(t, d["rpm"], label="encoder RPM", color="tab:blue")
    ax_rpm.axhline(0.0, color="grey", linewidth=0.6)
    ax_rpm.set_ylabel("RPM")
    ax_rpm.set_xlabel("time [s]")

    for start, end, state in _ecu_spans(t, d["ecu"]):
        for ax in (ax_ped, ax_pwm, ax_rpm):
            ax.axvspan(start, end, color="grey", alpha=0.15, linewidth=0)
        ax_ped.text(start, 1000, state, fontsize=8, va="top", color="dimgrey")

    if "speed_mode" in d:  # blue band along the PWM axis while closed loop is active
        on = [m > 0 for m in d["speed_mode"]]
        start = None
        for i, flag in enumerate(on + [False]):
            if flag and start is None:
                start = t[i]
            elif not flag and start is not None:
                end = t[i] if i < len(t) else t[-1]
                ax_pwm.axvspan(start, end, color="tab:blue", alpha=0.08, linewidth=0)
                ax_pwm.text(start, ax_pwm.get_ylim()[1], " PI", fontsize=8, va="top", color="tab:blue")
                start = None

    for ax in (ax_ped, ax_pwm, ax_rpm):
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right", fontsize=8)
    if args.t0 is not None or args.t1 is not None:
        ax_rpm.set_xlim(args.t0, args.t1)

    fig.tight_layout()
    out = args.output or os.path.splitext(args.csv)[0] + ".png"
    fig.savefig(out, dpi=120)
    print(f"[PLOT] {len(t)} rows -> {out}")
    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
