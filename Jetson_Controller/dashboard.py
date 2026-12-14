#!/usr/bin/env python3
"""Interactive terminal dashboard and non-blocking keyboard guard for Jetson_Controller."""

from __future__ import annotations

import sys
import termios
import time
import tty
from typing import Optional

from config import DashboardConfig
from serial_protocol import (
    CH_ACCEL,
    CH_BRAKE,
    CH_WHEEL,
    UsbSerialSplitSender,
    format_hex_packet,
)
from telemetry import rpm_to_kmh
from wheel_reader import ControlCommand, WheelInputReader


class TerminalKeyGuard:
    """Enables non-blocking single-key shortcuts without pressing Enter."""

    def __init__(self) -> None:
        self.fd: Optional[int] = None
        self.old_attr: Optional[list] = None

    def __enter__(self) -> "TerminalKeyGuard":
        if sys.stdin.isatty():
            try:
                self.fd = sys.stdin.fileno()
                self.old_attr = termios.tcgetattr(self.fd)
                tty.setcbreak(self.fd)
            except termios.error:
                self.fd = None
                self.old_attr = None
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        if self.fd is not None and self.old_attr is not None:
            try:
                termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_attr)
            except termios.error:
                pass


def render_steering_bar(steer_permille: int, width_half: int = 15) -> str:
    steps = max(0, min(width_half, int(round((abs(steer_permille) / 1000.0) * width_half))))
    if steer_permille < 0:
        left = ("-" * (width_half - steps)) + ("<" * steps)
        right = "-" * width_half
    elif steer_permille > 0:
        left = "-" * width_half
        right = (">" * steps) + ("-" * (width_half - steps))
    else:
        left = "-" * width_half
        right = "-" * width_half
    return f"[{left}|{right}]"


def render_pedal_bar(permille: int, width: int = 31) -> str:
    filled = int(round((max(0, min(1000, permille)) / 1000.0) * width))
    return "[" + ("#" * filled) + ("-" * (width - filled)) + "]"


def _format_telemetry(sender: UsbSerialSplitSender, dash_cfg: DashboardConfig) -> str:
    snap = sender.latest_telemetry
    if snap is None:
        return "(no binary 'T' telemetry yet)"
    age_ms = (time.monotonic() - snap.mono) * 1000.0
    if age_ms > dash_cfg.stale_timeout_ms:
        return f"NO SIGNAL (last {age_ms / 1000.0:.1f}s ago)"
    kmh = rpm_to_kmh(snap.rpm, dash_cfg.wheel_diameter_mm, dash_cfg.final_drive_ratio)
    motor = "" if snap.motor_fb_fresh else "  [MOTOR LINK LOST]"
    if snap.stall_fault:
        motor += "  !! STALL/ENCODER FAULT: motor cut, release accel !!"
    target = f" target={snap.target_rpm:5.1f}" if snap.speed_mode else ""
    return (
        f"st={snap.ecu_name} rpm={snap.rpm:+7.1f}{target} speed={kmh:+6.2f} km/h "
        f"pwm={snap.pwm_pct:+4d}%{motor}"
    )


def _format_drive_mode(cmd: ControlCommand, sender: UsbSerialSplitSender) -> str:
    want = "PI (closed loop)" if cmd.speed_mode_req else "OPEN loop"
    snap = sender.latest_telemetry
    if snap is None:
        return f"requested {want} | active ?"
    active = "PI (closed loop)" if snap.speed_mode else "OPEN loop"
    pending = "" if snap.speed_mode == cmd.speed_mode_req else "  (switches when stopped & accel released)"
    return f"requested {want} | active {active}{pending}"


def render_dashboard(
    reader: WheelInputReader,
    sender: UsbSerialSplitSender,
    cmd: ControlCommand,
    link_banner: str,
    user_notice: str,
    dash_cfg: Optional[DashboardConfig] = None,
    cue: str = "",
) -> None:
    mode_tag = "DRY-RUN PREVIEW" if sender.dry_run else f"LIVE USB 3-CH SPLIT ({sender.port})"
    badges = []
    if cmd.estop_active:
        badges.append("!! JETSON E-STOP ACTIVE (ACCEL=0, BRAKE=100%) !!")
    if cmd.brake_override_active:
        badges.append("[BRAKE OVERRIDE: ACCEL CUT]")
    if not cmd.connected:
        badges.append("!! WHEEL DISCONNECTED (FAIL-SAFE) !!")
    safety_str = (
        "  ".join(badges)
        if badges
        else "READY (Turn Ignition ON via Input STM32 BTN0 or [p] to enable CAN/Wheel/Motor)"
    )

    lines = [
        "=" * 100,
        f"Jetson Wheel/Pedals -> Input STM32 (USB Split) -> Motor STM32 (CAN) | {mode_tag}",
        "-" * 100,
        (
            f"Wheel    : {reader.dev_path} ({reader.device_name}) | "
            f"Steer=#{reader.cfg.steering_axis}, Accel=#{reader.cfg.throttle_axis}, "
            f"Brake=#{reader.cfg.brake_axis}"
        ),
        f"USB Link : {link_banner}",
        "Keys     : [SPACE] E-Stop  [p] ECU Power  [r] ECU Restart  [m]/wheel MODE Drive Mode  [b] Center  [q] Quit",
    ]
    if user_notice:
        lines.append(f"Notice   : {user_notice}")
    if cue:
        # Reverse video (+ bold red for LOAD) so the cue is readable at a glance
        style = "\033[1;7;31m" if cue.startswith(">>>") else "\033[7m"
        lines.append(f"{style}  {cue:<96}\033[0m")

    lines.extend(
        [
            "=" * 100,
            f"Safety   : {safety_str}",
            f"Drive    : {_format_drive_mode(cmd, sender)}",
            "-" * 100,
            (
                f"{'Channel':<15} {'Raw js0':>8} {'Command':>9} {'Percent':>9}  "
                f"{'Visual Gauge':<33} {'Separated USB Packet'}"
            ),
            "-" * 100,
            (
                f"{'1. Wheel (W)':<15} {cmd.raw_steering:>8d} {cmd.steer_permille:>+9d} "
                f"{cmd.steer_pct:>+8.1f}%  {render_steering_bar(cmd.steer_permille):<33} "
                f"[{format_hex_packet(sender.last_packets[CH_WHEEL])}] (#{sender.tx_counts[CH_WHEEL]})"
            ),
            (
                f"{'2. Accel (A)':<15} {cmd.raw_throttle:>8d} {cmd.throttle_permille:>9d} "
                f"{cmd.throttle_pct:>8.1f}%  {render_pedal_bar(cmd.throttle_permille):<33} "
                f"[{format_hex_packet(sender.last_packets[CH_ACCEL])}] (#{sender.tx_counts[CH_ACCEL]})"
            ),
            (
                f"{'3. Brake (B)':<15} {cmd.raw_brake:>8d} {cmd.brake_permille:>9d} "
                f"{cmd.brake_pct:>8.1f}%  {render_pedal_bar(cmd.brake_permille):<33} "
                f"[{format_hex_packet(sender.last_packets[CH_BRAKE])}] (#{sender.tx_counts[CH_BRAKE]})"
            ),
            "-" * 100,
            f"Input ECU: {sender.last_ecu_line}",
            f"Telemetry: {_format_telemetry(sender, dash_cfg or DashboardConfig())}",
        ]
    )
    if sender.last_error:
        lines.append(f"UART Err : {sender.last_error} (total errs={sender.tx_errors})")
    lines.append("=" * 100)

    sys.stdout.write("\033[H" + "\n".join(f"{line}\033[K" for line in lines) + "\033[J")
    sys.stdout.flush()
