#!/usr/bin/env python3
"""
Scripted pedal profile for repeatable open-loop vs closed-loop (PI) comparisons.

drive_controller.py --profile step [--profile-repeat N] replaces the driver's accel /
brake pedals with a fixed sequence so every run gets exactly the same input:

  for each block (OPEN, PI, OPEN, PI, ... N times):
    switch drive mode (wait until Motor_Controller reports it, standstill required)
    settle 2 s
    accel 30 % 6 s -> brake 30 % 1.5 s -> rest 2.5 s
    accel 60 % 6 s -> brake ...  -> rest
    accel 100 % 6 s -> brake ... -> rest

Safety: the profile only ever lowers authority it does not own. Steering stays with the
wheel; Jetson E-Stop (SPACE), wheel disconnect, or the driver pressing the real brake
pedal aborts the profile at once (accel 0, brake from the pedal / fail-safe). The ECU
interlocks (RUN gating, watchdogs, B1, E-Stop switch) are untouched.

--profile cruise is the load-disturbance variant (for disturbance_analysis.py): per block
the accel is held at CRUISE_ACCEL for the whole cruise while the screen cues the driver
to press something against the lifted wheel ("LOAD") and to let go ("FREE"):

    settle 2 s -> accel warm-up 5 s -> (LOAD 3 s -> FREE 6 s) x 5 -> brake -> rest

--profile demo is the short cruise for filming (no hand on the pedal): 2 LOAD/FREE events
per block, and after the OPEN block it stops and waits (no timeout) until the driver
presses MODE on the wheel or [m] - so the switch to PI happens on camera - then runs the
PI block. Labels match cruise, so the log works with disturbance_analysis.py too.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import List, Optional, Tuple

from telemetry import ECU_RUN, TelemetrySnapshot
from wheel_reader import ControlCommand

STEP_LEVELS = (300, 600, 1000)   # accel permille
HOLD_S = 6.0
BRAKE_S = 1.5
BRAKE_PERMILLE = 300
REST_S = 2.5
SETTLE_S = 2.0
MODE_SWITCH_TIMEOUT_S = 5.0
WAIT_RUN_TIMEOUT_S = 30.0
DRIVER_BRAKE_ABORT_PERMILLE = 100
STANDSTILL_RPM = 5.0
CRUISE_ACCEL = 500                # accel permille held during a cruise block
CRUISE_WARMUP_S = 5.0
CRUISE_LOAD_S = 3.0
CRUISE_FREE_S = 6.0
CRUISE_EVENTS = 5
DEMO_EVENTS = 2
PROFILE_KINDS = ("step", "cruise", "demo")
TELEMETRY_MAX_AGE_S = 0.5


@dataclass(frozen=True)
class Segment:
    label: str
    duration: float
    accel: int
    brake: int


def _events(kind: str) -> int:
    return DEMO_EVENTS if kind == "demo" else CRUISE_EVENTS


def _block_segments(mode: str, kind: str = "step") -> List[Segment]:
    segs = [Segment(f"{mode}-settle", SETTLE_S, 0, 0)]
    if kind in ("cruise", "demo"):
        segs.append(Segment(f"{mode}-cruise-warmup", CRUISE_WARMUP_S, CRUISE_ACCEL, 0))
        for k in range(1, _events(kind) + 1):
            segs += [
                Segment(f"{mode}-cruise-LOAD{k}", CRUISE_LOAD_S, CRUISE_ACCEL, 0),
                Segment(f"{mode}-cruise-FREE{k}", CRUISE_FREE_S, CRUISE_ACCEL, 0),
            ]
        segs += [
            Segment(f"{mode}-cruise-brake", BRAKE_S, 0, BRAKE_PERMILLE),
            Segment(f"{mode}-cruise-rest", REST_S, 0, 0),
        ]
        return segs
    for lvl in STEP_LEVELS:
        pct = lvl // 10
        segs += [
            Segment(f"{mode}-accel{pct}", HOLD_S, lvl, 0),
            Segment(f"{mode}-brake{pct}", BRAKE_S, 0, BRAKE_PERMILLE),
            Segment(f"{mode}-rest{pct}", REST_S, 0, 0),
        ]
    return segs


class StepProfile:
    """State machine: WAIT_RUN -> (SWITCH mode -> run segments) per block -> DONE / ABORTED."""

    def __init__(self, repeat: int = 1, kind: str = "step") -> None:
        if kind not in PROFILE_KINDS:
            raise ValueError(f"unknown profile kind: {kind}")
        self.kind = kind
        self.blocks: List[str] = ["OPEN", "PI"] * max(1, int(repeat))
        self.block_idx = 0
        self.phase = "WAIT_RUN"       # WAIT_RUN | SWITCH | RUN | DONE | ABORTED
        self.label = "wait-run"
        self.message = "Profile: turn ignition ON ([p]) - waiting for ECU RUN"
        self.cue = ""                 # cruise: big LOAD / FREE banner for the dashboard
        self._wait_driver = False
        self._req0: Optional[bool] = None
        self._phase_t0: Optional[float] = None
        self._segs: List[Segment] = []
        self._seg_idx = 0
        self._seg_t0 = 0.0

    @property
    def finished(self) -> bool:
        return self.phase in ("DONE", "ABORTED")

    @property
    def total_seconds(self) -> float:
        per_block = sum(s.duration for s in _block_segments("X", self.kind))
        return per_block * len(self.blocks)

    def _abort(self, why: str) -> None:
        self.phase = "ABORTED"
        self.label = "aborted"
        self.message = f"Profile ABORTED: {why}"

    def _start_switch(self, now: float) -> None:
        self.phase = "SWITCH"
        self._phase_t0 = now
        mode = self.blocks[self.block_idx]
        self.label = f"{mode}-switch"
        self.message = f"Profile block {self.block_idx + 1}/{len(self.blocks)}: switching to {mode}"
        # demo: the switch to PI is the driver's own button press (on camera)
        self._wait_driver = self.kind == "demo" and mode == "PI"
        self._req0 = None
        if self._wait_driver:
            self.label = f"{mode}-wait-driver"
            self.cue = f"Press MODE (wheel) or [m] to switch to {mode}"

    def step(
        self, cmd: ControlCommand, snap: Optional[TelemetrySnapshot], now: float
    ) -> Tuple[ControlCommand, str]:
        """Returns (command to send, label for logging). Call every loop iteration."""
        self.cue = ""
        if self.finished:
            return cmd, self.label

        # Driver / safety takeover: never fight these
        if cmd.estop_active:
            self._abort("Jetson E-Stop")
            return cmd, self.label
        if not cmd.connected:
            self._abort("wheel disconnected")
            return cmd, self.label
        if cmd.brake_permille >= DRIVER_BRAKE_ABORT_PERMILLE:
            self._abort("driver pressed the brake pedal")
            return replace(cmd, throttle_permille=0), self.label

        fresh = snap is not None and (now - snap.mono) <= TELEMETRY_MAX_AGE_S
        running = fresh and snap.ecu_state == ECU_RUN and snap.motor_enable
        if self._phase_t0 is None:
            self._phase_t0 = now

        if self.phase == "WAIT_RUN":
            if running:
                self._start_switch(now)
            elif now - self._phase_t0 > WAIT_RUN_TIMEOUT_S:
                self._abort("ECU never reached RUN")
            return replace(cmd, throttle_permille=0, brake_permille=0), self.label

        if not running:
            self._abort("ECU left RUN or telemetry lost (E-Stop / ignition / link)")
            return replace(cmd, throttle_permille=0), self.label

        mode = self.blocks[self.block_idx]
        want_pi = mode == "PI"

        if self.phase == "SWITCH" and self._wait_driver:
            if self._req0 is None:
                self._req0 = cmd.speed_mode_req
            if cmd.speed_mode_req == self._req0:
                self.label = f"{mode}-wait-driver"
                self.message = (f"Profile block {self.block_idx + 1}/{len(self.blocks)}: "
                                f"press MODE (wheel) or [m] to switch to {mode}")
                self.cue = f"Press MODE (wheel) or [m] to switch to {mode}"
                # Keep the current mode and stay stopped until the driver toggles
                return replace(cmd, throttle_permille=0, brake_permille=BRAKE_PERMILLE,
                               speed_mode_req=not want_pi), self.label
            self._wait_driver = False
            self._phase_t0 = now
            self.label = f"{mode}-switch"

        if self.phase == "SWITCH":
            hold = replace(cmd, throttle_permille=0, brake_permille=BRAKE_PERMILLE,
                           speed_mode_req=want_pi)
            stopped = abs(snap.rpm) < STANDSTILL_RPM
            if snap.speed_mode == want_pi and stopped:
                self.phase = "RUN"
                self._segs = _block_segments(mode, self.kind)
                self._seg_idx = 0
                self._seg_t0 = now
                self.label = self._segs[0].label
            elif now - self._phase_t0 > MODE_SWITCH_TIMEOUT_S:
                self._abort(f"Motor ECU did not switch to {mode} (standstill?)")
            return hold, self.label

        # phase == RUN
        while now - self._seg_t0 >= self._segs[self._seg_idx].duration:
            self._seg_t0 += self._segs[self._seg_idx].duration
            self._seg_idx += 1
            if self._seg_idx >= len(self._segs):
                self.block_idx += 1
                if self.block_idx >= len(self.blocks):
                    self.phase = "DONE"
                    self.label = "done"
                    self.message = "Profile DONE"
                    return replace(cmd, throttle_permille=0, brake_permille=0), self.label
                self._start_switch(now)
                return replace(cmd, throttle_permille=0, brake_permille=BRAKE_PERMILLE,
                               speed_mode_req=(self.blocks[self.block_idx] == "PI"
                                               and not self._wait_driver)), self.label
        seg = self._segs[self._seg_idx]
        self.label = seg.label
        left = seg.duration - (now - self._seg_t0)
        if "-cruise-LOAD" in seg.label:
            self.cue = (f">>> LOAD {seg.label.rsplit('LOAD', 1)[1]}/{_events(self.kind)} [{mode}]: "
                        f"PRESS the wheel  {left:3.1f}s <<<")
        elif "-cruise-FREE" in seg.label:
            self.cue = (f"FREE {seg.label.rsplit('FREE', 1)[1]}/{_events(self.kind)} [{mode}]: "
                        f"hands off  {left:3.1f}s")
        elif "-cruise-warmup" in seg.label:
            self.cue = f"warm-up [{mode}]: hands off, first LOAD in {left:3.1f}s"
        self.message = (f"Profile block {self.block_idx + 1}/{len(self.blocks)} [{mode}] "
                        f"{seg.label} ({left:4.1f}s left)")
        return replace(cmd, throttle_permille=seg.accel, brake_permille=seg.brake,
                       speed_mode_req=want_pi), self.label
