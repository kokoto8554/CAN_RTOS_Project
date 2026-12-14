#!/usr/bin/env python3
"""
Load-disturbance analysis: what happens when friction is applied to the spinning wheel
and then removed (the PI integrator wind-up "surge"), OPEN vs PI, before vs after a change.

Works on any drive_controller.py --csv log. Hold the accel pedal steady (wheels lifted),
let the speed settle, press something against the wheel for a few seconds, release,
wait until it settles again, repeat. Do it in OPEN and in PI mode (the mode is taken
from the logged speed_mode column, i.e. what Motor_Controller actually ran).

Detection, per cruise segment (RUN, accel >= 10 % held within +-5 %p, no brake, no
stall fault, one drive mode):
  reference   : PI -> target RPM at load onset; OPEN -> median RPM of the last 1 s
                before onset (open loop has no target)
  load onset  : RPM drops more than --drop % below the reference
  settled     : RPM back within +-band % of the reference AND duty back within
                +-PWM_SETTLE_TOL %p of its pre-load value, for SETTLE_HOLD_S. The duty
                condition keeps a PI that has recovered the speed *under* load (with a
                wound-up duty) from counting as settled before the friction is removed.

Metrics per event:
  sag %        : (ref - min RPM) / ref           load rejection (smaller = stiffer)
  overshoot %  : (max RPM after the dip - ref) / ref, >= 0   the surge on release
  over-band s  : time spent above ref * (1 + band)          how long the surge lasts
  settle s     : peak -> settled (only when the overshoot leaves the band)
  PWM base/peak: duty before the load / highest duty during the event (wind-up)

  python3 disturbance_analysis.py logs/drive_a.csv
  python3 disturbance_analysis.py "before=logs/a.csv" "after=logs/b.csv" -o logs/disturb.png

Needs matplotlib only for the plot (metrics are printed without it).
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import statistics
import sys
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

MIN_ACCEL = 100          # permille: below this it is not a cruise
ACCEL_TOL = 50           # permille: pedal may wander this much within one segment
BRAKE_MAX = 20           # permille: Motor_Controller cuts drive / resets PI from 20
WARMUP_S = 2.5           # skip the start-up (and PI kick) of each segment
HIST_S = 1.0             # pre-load window for the OPEN reference / PWM baseline
HIST_MIN_S = 0.8         # ... must cover at least this much
GAP_S = 0.5              # a telemetry gap longer than this splits a segment
PWM_SETTLE_TOL = 6       # %p
SETTLE_HOLD_S = 1.0
MIN_DROP_SAMPLES = 2     # unique 10 Hz samples below the drop threshold (rejects noise)
MAX_EVENT_S = 20.0


@dataclass
class Sample:
    t: float
    mode: str            # "OPEN" / "PI"
    accel: int
    brake: int
    pwm: int
    target: float
    rpm: float
    ok: bool             # RUN and no stall fault


@dataclass
class Event:
    label: str
    mode: str
    t_onset: float
    ref: float
    pwm_base: float
    samples: List[Sample] = field(default_factory=list)
    complete: bool = False
    m: Dict[str, float] = field(default_factory=dict)


def load_samples(path: str) -> List[Sample]:
    out: List[Sample] = []
    last_key, last_t = None, -1.0
    with open(path, newline="", encoding="ascii") as f:
        for row in csv.DictReader(f):
            s = Sample(
                t=float(row["t_s"]),
                mode="PI" if row["speed_mode"] == "1" else "OPEN",
                accel=int(row["accel"]),
                brake=int(row["brake"]),
                pwm=int(row["pwm_pct"]),
                target=float(row["target_rpm"]),
                rpm=float(row["rpm"]),
                ok=(row["ecu"] == "RUN" and row["stall_fault"] == "0"),
            )
            # Motor feedback is 10 Hz, telemetry 20 Hz: drop the repeated rows, but keep one
            # every 0.1 s so a genuinely constant RPM does not look like a telemetry gap
            key = (s.rpm, s.pwm, s.mode, s.accel, s.brake)
            if key == last_key and s.t - last_t < 0.095:
                continue
            last_key, last_t = key, s.t
            out.append(s)
    return out


def cruise_segments(samples: List[Sample]) -> List[List[Sample]]:
    segs: List[List[Sample]] = []
    cur: List[Sample] = []
    for s in samples:
        usable = s.ok and s.brake < BRAKE_MAX and s.accel >= MIN_ACCEL
        same = (cur and s.mode == cur[0].mode and abs(s.accel - cur[0].accel) <= ACCEL_TOL
                and s.t - cur[-1].t <= GAP_S)
        if usable and (not cur or same):
            cur.append(s)
            continue
        if cur:
            segs.append(cur)
        cur = [s] if usable else []
    if cur:
        segs.append(cur)
    return segs


def detect_events(seg: List[Sample], label: str, drop: float, band: float) -> List[Event]:
    events: List[Event] = []
    hist: List[Sample] = []
    ev: Optional[Event] = None
    t0 = seg[0].t
    for s in seg:
        if s.t - t0 < WARMUP_S:
            continue
        if ev is None:
            hist = [h for h in hist if h.t >= s.t - HIST_S]
            if hist and s.t - hist[0].t >= HIST_MIN_S:
                if s.mode == "PI" and s.target > 0:
                    ref = s.target
                else:
                    ref = statistics.median(h.rpm for h in hist)
                if ref > 0 and s.rpm < ref * (1 - drop):
                    ev = Event(label, s.mode, s.t, ref, statistics.median(h.pwm for h in hist), [s])
                    continue
            hist.append(s)
            continue

        ev.samples.append(s)
        if _settled_since(ev, band) is not None or s.t - ev.t_onset > MAX_EVENT_S:
            ev.complete = s.t - ev.t_onset <= MAX_EVENT_S
            _finish(ev, events, drop, band)
            ev, hist = None, []
    if ev is not None:
        _finish(ev, events, drop, band)
    return events


def _in_band(ev: Event, s: Sample, band: float) -> bool:
    return abs(s.rpm - ev.ref) <= ev.ref * band and abs(s.pwm - ev.pwm_base) <= PWM_SETTLE_TOL


def _settled_since(ev: Event, band: float) -> Optional[float]:
    """Start time of the trailing in-band run if it already lasts SETTLE_HOLD_S."""
    start = None
    for s in reversed(ev.samples):
        if not _in_band(ev, s, band):
            break
        start = s.t
    if start is not None and ev.samples[-1].t - start >= SETTLE_HOLD_S:
        return start
    return None


def _finish(ev: Event, events: List[Event], drop: float, band: float) -> None:
    below = sum(1 for s in ev.samples if s.rpm < ev.ref * (1 - drop))
    if below < MIN_DROP_SAMPLES:
        return  # a single noisy sample, not a load
    ss = ev.samples
    i_min = min(range(len(ss)), key=lambda i: ss[i].rpm)
    after = ss[i_min:]
    peak = max(after, key=lambda s: s.rpm)
    over = max(0.0, (peak.rpm - ev.ref) / ev.ref * 100)
    over_s = 0.0
    for a, b in zip(ss, ss[1:]):
        if a.rpm > ev.ref * (1 + band):
            over_s += b.t - a.t
    settled = _settled_since(ev, band) if ev.complete else None
    settle_s = (settled - peak.t) if (settled is not None and over > band * 100) else math.nan
    ev.m = {
        "sag_pct": (ev.ref - ss[i_min].rpm) / ev.ref * 100,
        "over_pct": over,
        "over_s": over_s,
        "settle_s": settle_s,
        "t_peak": peak.t - ev.t_onset,
        "pwm_base": ev.pwm_base,
        "pwm_peak": float(max(s.pwm for s in ss)),
        "dur_s": ss[-1].t - ev.t_onset,
    }
    events.append(ev)


def analyze(path: str, label: str, drop: float, band: float) -> List[Event]:
    events: List[Event] = []
    for seg in cruise_segments(load_samples(path)):
        events += detect_events(seg, label, drop, band)
    return events


def _fmt(v: float, spec: str) -> str:
    return "-" if math.isnan(v) else format(v, spec)


def print_report(events: List[Event]) -> None:
    print(f"{'label':<10} {'mode':>4} {'#':>2} | {'t[s]':>7} {'ref':>6} {'sag%':>6} {'over%':>6} "
          f"{'over-band s':>11} {'settle s':>8} {'PWM base→peak':>14}")
    counters: Dict[Tuple[str, str], int] = {}
    for ev in events:
        k = counters[(ev.label, ev.mode)] = counters.get((ev.label, ev.mode), 0) + 1
        m = ev.m
        note = "" if ev.complete else "  (not settled before segment end)"
        print(f"{ev.label:<10} {ev.mode:>4} {k:>2} | {ev.t_onset:7.1f} {ev.ref:6.0f} {m['sag_pct']:6.1f} "
              f"{m['over_pct']:6.1f} {m['over_s']:11.2f} {_fmt(m['settle_s'], '8.2f')} "
              f"{m['pwm_base']:6.0f} → {m['pwm_peak']:3.0f}{note}")

    print("\nsummary (mean ± std over events)")
    print(f"{'label':<10} {'mode':>4} {'n':>2} | {'sag%':>11} {'over%':>11} {'over-band s':>11} "
          f"{'settle s':>11} {'PWM peak':>9}")
    for (label, mode) in counters:
        evs = [e for e in events if e.label == label and e.mode == mode]

        def ms(key: str) -> str:
            vals = [e.m[key] for e in evs if not math.isnan(e.m[key])]
            if not vals:
                return f"{'-':>11}"
            sd = statistics.pstdev(vals) if len(vals) > 1 else 0.0
            return f"{statistics.fmean(vals):5.1f}±{sd:5.1f}"

        print(f"{label:<10} {mode:>4} {len(evs):>2} | {ms('sag_pct')} {ms('over_pct')} {ms('over_s')} "
              f"{ms('settle_s')} {ms('pwm_peak'):>9}")


def plot(events: List[Event], out: str, band: float, show: bool) -> None:
    try:
        import matplotlib
        if not show:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("[WARN] matplotlib not installed: metrics only", file=sys.stderr)
        return

    groups: List[Tuple[str, str]] = []
    for ev in events:
        if (ev.label, ev.mode) not in groups:
            groups.append((ev.label, ev.mode))
    colors = {"OPEN": "tab:orange", "PI": "tab:blue"}
    labels = list(dict.fromkeys(g[0] for g in groups))
    styles = ("-", "--", ":", "-.")

    fig, (ax_r, ax_p) = plt.subplots(2, 1, sharex=True, figsize=(11, 7))
    fig.suptitle("Load disturbance: friction applied then removed (aligned at load onset)")
    ax_r.axhspan(100 - band * 100, 100 + band * 100, color="0.85", alpha=0.5, label=f"±{band * 100:.0f} % band")
    ax_r.axhline(100, color="black", linewidth=0.8)
    seen = set()
    for ev in events:
        ls = styles[labels.index(ev.label) % len(styles)]
        name = f"{ev.label} {ev.mode}" if len(labels) > 1 else ev.mode
        t = [s.t - ev.t_onset for s in ev.samples]
        ax_r.plot(t, [s.rpm / ev.ref * 100 for s in ev.samples], color=colors[ev.mode], linestyle=ls,
                  alpha=0.8, label=None if name in seen else name)
        ax_p.plot(t, [s.pwm for s in ev.samples], color=colors[ev.mode], linestyle=ls, alpha=0.8,
                  drawstyle="steps-post")
        seen.add(name)
    ax_r.set_ylabel("RPM [% of reference]")
    ax_p.set_ylabel("PWM [%]")
    ax_p.set_xlabel("time since load onset [s]")
    for ax in (ax_r, ax_p):
        ax.grid(True, alpha=0.3)
    ax_r.legend(fontsize=8, loc="lower right")
    fig.tight_layout()
    fig.savefig(out, dpi=120)
    print(f"[PLOT] -> {out}")
    if show:
        plt.show()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("entries", nargs="+", help="CSV or LABEL=CSV")
    ap.add_argument("--drop", type=float, default=15.0, help="load onset: RPM drop below reference [%%] (default 15)")
    ap.add_argument("--band", type=float, default=10.0, help="settle / overshoot band [%%] (default 10)")
    ap.add_argument("-o", "--output", help="PNG path (default: <csv>_disturb.png or disturb_compare.png)")
    ap.add_argument("--no-plot", action="store_true")
    ap.add_argument("--show", action="store_true")
    args = ap.parse_args()

    entries: List[Tuple[str, str]] = []
    for e in args.entries:
        label, sep, path = e.partition("=")
        entries.append((label, path) if sep else (os.path.splitext(os.path.basename(e))[0][-6:], e))

    drop, band = args.drop / 100, args.band / 100
    events: List[Event] = []
    for label, path in entries:
        events += analyze(path, label, drop, band)
    if not events:
        print("[ERROR] no load events found (steady accel in RUN, then an RPM drop > "
              f"{args.drop:.0f} %)", file=sys.stderr)
        sys.exit(1)

    print_report(events)
    if not args.no_plot:
        if args.output:
            out = args.output
        elif len(entries) == 1:
            out = os.path.splitext(entries[0][1])[0] + "_disturb.png"
        else:
            out = os.path.join(os.path.dirname(entries[0][1]) or ".", "disturb_compare.png")
        plot(events, out, band, args.show)


if __name__ == "__main__":
    main()
