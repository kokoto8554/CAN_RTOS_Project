#!/usr/bin/env python3
"""
Friction-release figure from two drive_controller.py --profile cruise logs: wheel speed
(% of target) and PWM around every LOAD -> FREE cue, PI before vs after a firmware change,
open loop (both logs pooled) as reference. Line = mean over the events, band = min..max;
the peak labels are the mean of the per-event peaks (the mean curve smears peaks whose
timing differs). Events with a stall fault in the window are skipped.

  python3 release_overlay.py BEFORE.csv AFTER.csv -o ../docs/experiment/figures/12_pi_windup_fix.png
"""
import argparse
import csv
import statistics

import matplotlib
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager

PRE_S, POST_S, DT = 3.5, 5.0, 0.02
GRID = np.arange(-PRE_S, POST_S + 1e-9, DT)

INK = "#191919"
INK_2 = "#666666"
GRID_C = "#e6e6e6"
C_BEFORE = "#f47230"   # categorical slot 2
C_AFTER = "#257de0"    # categorical slot 1
C_OPEN = "#9c9c9c"     # neutral reference


def load(path):
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            rows.append((float(r["t_s"]), r["profile"], float(r["rpm"]),
                         float(r["target_rpm"]), float(r["pwm_pct"]), r["stall_fault"]))
    return rows


def events(rows, mode):
    """Yield (t, rpm % of reference, pwm) arrays per LOAD->FREE transition of one mode."""
    out = []
    for i in range(1, len(rows)):
        prev, cur = rows[i - 1][1], rows[i][1]
        if not (prev.startswith(f"{mode}-cruise-LOAD") and cur.startswith(f"{mode}-cruise-FREE")):
            continue
        t0 = rows[i][0]
        load_start = next(r[0] for r in rows if r[1] == prev)
        win = [r for r in rows if t0 - PRE_S - 0.1 <= r[0] <= t0 + POST_S + 0.1]
        if any(r[5] == "1" for r in win):
            continue
        if mode == "PI":
            ref = rows[i][3]
        else:
            ref = statistics.median(r[2] for r in rows if load_start - 1.0 <= r[0] < load_start)
        t = np.array([r[0] - t0 for r in win])
        out.append((np.interp(GRID, t, [100.0 * r[2] / ref for r in win]),
                    np.interp(GRID, t, [r[4] for r in win])))
    return out


def stack(evts):
    rpm = np.array([e[0] for e in evts])
    pwm = np.array([e[1] for e in evts])
    return rpm, pwm


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("before")
    ap.add_argument("after")
    ap.add_argument("-o", "--out", default="release_overlay.png")
    a = ap.parse_args()

    for fam in ("Noto Sans CJK KR", "Noto Sans CJK JP"):
        if any(fam in f.name for f in font_manager.fontManager.ttflist):
            matplotlib.rcParams["font.family"] = fam
            break
    matplotlib.rcParams.update({
        "axes.unicode_minus": False, "font.size": 15, "axes.edgecolor": GRID_C,
        "axes.labelcolor": INK_2, "xtick.color": INK_2, "ytick.color": INK_2,
        "axes.spines.top": False, "axes.spines.right": False,
    })

    b, af = load(a.before), load(a.after)
    series = [
        ("개루프 (참고)", C_OPEN, stack(events(b, "OPEN") + events(af, "OPEN")), (0, (5, 3))),
        ("PI 수정 전", C_BEFORE, stack(events(b, "PI")), "-"),
        ("PI 수정 후", C_AFTER, stack(events(af, "PI")), "-"),
    ]

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8), sharex=True,
                                   gridspec_kw={"height_ratios": [3, 2], "hspace": 0.12})
    fig.subplots_adjust(left=0.09, right=0.97, top=0.85, bottom=0.09)

    for ax in (ax1, ax2):
        ax.axvspan(-3.0, 0.0, color="#f3f3f3", zorder=0, lw=0)
        ax.axvline(0, color=INK_2, lw=1, zorder=1)
        ax.grid(axis="y", color=GRID_C, lw=0.8)
        ax.set_axisbelow(True)
    ax1.text(-1.5, 0.97, "마찰", transform=ax1.get_xaxis_transform(),
             ha="center", va="top", color=INK_2, fontsize=15)
    ax1.text(0.08, 0.97, "손 뗌", transform=ax1.get_xaxis_transform(),
             ha="left", va="top", color=INK_2, fontsize=15)

    ax1.axhline(100, color=INK_2, lw=1, ls=(0, (2, 2)))
    ax1.text(POST_S, 102, "목표", ha="right", va="bottom", color=INK_2, fontsize=13)
    ax2.axhline(80, color=INK_2, lw=1, ls=(0, (2, 2)))
    ax2.text(-PRE_S + 0.05, 81.5, "상한 80 %", ha="left", va="bottom", color=INK_2, fontsize=13)

    post = GRID >= 0
    handles = []
    peak_mean = {}
    for name, color, (rpm, pwm), ls in series:
        n = len(rpm)
        is_open = name.startswith("개루프")
        band = 0.08 if is_open else 0.14
        for ax, arr in ((ax1, rpm), (ax2, pwm)):
            ax.fill_between(GRID, arr.min(0), arr.max(0), color=color, alpha=band, lw=0)
            (h,) = ax.plot(GRID, arr.mean(0), color=color, lw=2.6, ls=ls, solid_capstyle="round")
        handles.append((h, name))
        m = rpm.mean(0)
        k = int(np.argmax(np.where(post, m, -1e9)))
        # Per-event peak (the mean curve smears peaks that differ in timing)
        peaks = rpm[:, post].max(1) - 100.0
        peak_mean[name] = peaks.mean()
        if not is_open:
            ax1.plot(GRID[k], m[k], "o", ms=8, color=color, mec="white", mew=2, zorder=5)
            off = (0, 12) if "전" in name else (-12, 10)
            ax1.annotate(f"+{peaks.mean():.0f} %", (GRID[k], m[k]), xytext=off,
                         textcoords="offset points", color=INK, fontsize=19, fontweight="bold",
                         ha="center" if off[0] == 0 else "right", va="bottom")
    fig.legend([h for h, _ in handles], [t for _, t in handles], loc="upper left",
               bbox_to_anchor=(0.085, 0.925), ncol=3, frameon=False, fontsize=15,
               handlelength=2.6, columnspacing=2.0)

    ax1.set_ylabel("속도 (목표 대비 %)")
    ax2.set_ylabel("PWM (%)")
    ax2.set_xlabel("시간 (s)")
    ax1.set_ylim(0, 160)
    ax2.set_ylim(40, 90)
    ax2.set_xlim(-PRE_S, POST_S)

    fig.text(0.09, 0.945, "PI 적분 Wind-up으로 인한 급발진 해결", fontsize=28,
             fontweight="bold", color=INK)

    fig.savefig(a.out, dpi=160, facecolor="white")
    print(a.out)


if __name__ == "__main__":
    main()
