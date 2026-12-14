#!/usr/bin/env python3
"""
Jetson PXN V9 Gen2 -> Input_Controller STM32 (RTOS) 3-Channel Split USB Controller.

Reads Steering (#0), Accel (#2), and Brake (#5) from /dev/input/js0 and sends each
channel independently over USB CDC UART (115200 8N1) to Input_Controller STM32, which
gates CAN communication (PA11/PA12, 500 kbps) by ignition state to Motor_Controller STM32.
"""

from __future__ import annotations

import argparse
import os
import selectors
import sys
import time

from config import AppConfig
from dashboard import TerminalKeyGuard, render_dashboard
from serial_protocol import (
    CH_ACCEL,
    CH_BRAKE,
    CH_WHEEL,
    UsbSerialSplitSender,
    format_hex_packet,
)
from drive_profile import PROFILE_KINDS, StepProfile
from telemetry import TelemetryCsvLogger, TelemetryUdpPublisher
from wheel_reader import ControlCommand, WheelInputReader


def parse_args() -> argparse.Namespace:
    default_cfg = os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "controller_config.json"
    )
    parser = argparse.ArgumentParser(
        description="PXN V9 Gen2 -> Input STM32 (3-Channel Split USB) -> Motor STM32 (CAN)"
    )
    parser.add_argument(
        "-c",
        "--config",
        type=str,
        default=default_cfg,
        help=f"Path to JSON config (default: {default_cfg})",
    )
    parser.add_argument(
        "-p",
        "--port",
        type=str,
        default=None,
        help="Override Input STM32 serial port (e.g., /dev/ttyACM0)",
    )
    parser.add_argument(
        "--baud",
        type=int,
        default=None,
        help="Override UART baudrate (default: 115200)",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Preview 3 separated channel packets without opening USB serial",
    )
    parser.add_argument(
        "--stream",
        action="store_true",
        help="Print scrolling lines instead of interactive dashboard",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="Optional run duration in seconds (0 = run until quit)",
    )
    parser.add_argument(
        "--no-udp",
        action="store_true",
        help="Do not forward STM32 telemetry to the gauge (gauge_app.py) over UDP",
    )
    parser.add_argument(
        "--csv",
        nargs="?",
        const="auto",
        default=None,
        metavar="PATH",
        help="Log every STM32 telemetry snapshot (20 Hz) to CSV "
        "(no PATH: logs/drive_YYYYmmdd_HHMMSS.csv; plot with plot_log.py)",
    )
    parser.add_argument(
        "--profile",
        choices=PROFILE_KINDS,
        default=None,
        help="Scripted pedal test: OPEN then PI blocks. step = accel 30/60/100%% steps; "
        "cruise = accel held at 50%% with on-screen LOAD/FREE cues for a friction test; "
        "demo = cruise with 2 events per mode, waits for MODE / [m] before the PI block "
        "(implies --csv; steering stays manual; SPACE / brake pedal aborts)",
    )
    parser.add_argument(
        "--profile-repeat",
        type=int,
        default=1,
        metavar="N",
        help="Repeat the OPEN+PI block pair N times, alternating (default 1)",
    )
    args = parser.parse_args()
    if args.profile and args.csv is None:
        args.csv = "auto"
    return args


def _resolve_csv_path(arg: str) -> str:
    if arg != "auto":
        return arg
    log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
    os.makedirs(log_dir, exist_ok=True)
    return os.path.join(log_dir, time.strftime("drive_%Y%m%d_%H%M%S.csv"))


def _apply_profile(profile, reader, sender, now):
    """Returns the command to send (profile override, or the driver's own)."""
    cmd = reader.get_command()
    if profile is None or profile.finished:
        return cmd, ""
    return profile.step(cmd, sender.latest_telemetry, now)


def _format_stream_line(
    cmd: ControlCommand,
    sender: UsbSerialSplitSender,
    sent_w: bool,
    sent_a: bool,
    sent_b: bool,
) -> str:
    parts = []
    if sent_w:
        parts.append(
            f"W={cmd.steer_permille:+5d} [{format_hex_packet(sender.last_packets[CH_WHEEL])}]"
        )
    if sent_a:
        parts.append(
            f"A={cmd.throttle_permille:4d} [{format_hex_packet(sender.last_packets[CH_ACCEL])}]"
        )
    if sent_b:
        parts.append(
            f"B={cmd.brake_permille:4d} [{format_hex_packet(sender.last_packets[CH_BRAKE])}]"
        )
    return "TX -> " + " | ".join(parts)


def _handle_key_input(
    ch: str, reader: WheelInputReader, sender: UsbSerialSplitSender
) -> tuple[bool, str]:
    """Processes single-key terminal command. Returns (keep_running, notice_text)."""
    if ch in ("q", "Q"):
        return False, ""
    if ch == " ":
        engaged = reader.toggle_estop()
        return True, "JETSON E-STOP ENGAGED" if engaged else "Jetson E-Stop released."
    if ch in ("b", "B"):
        offset = reader.calibrate_center()
        return True, f"Steering center calibrated (raw offset={offset})."
    if ch in ("p", "P"):
        turned_on = sender.send_ecu_power_toggle(reader.get_command(), time.monotonic())
        return True, f"Sent ECU Power {'ON' if turned_on else 'OFF'} command."
    if ch in ("r", "R"):
        sender.send_ecu_restart(reader.get_command(), time.monotonic())
        return True, "Sent ECU Restart command."
    if ch in ("m", "M"):
        on = reader.toggle_speed_mode()
        return True, (
            "Speed mode PI (closed loop) requested - switches at standstill."
            if on else "Open-loop mode requested - switches at standstill."
        )
    return True, ""


def main() -> None:
    args = parse_args()

    if not os.path.exists(args.config):
        print(f"[ERROR] Config file not found: {args.config}", file=sys.stderr)
        sys.exit(1)

    cfg = AppConfig.from_json(args.config)
    port = args.port or cfg.serial.port
    stlink_serial = "" if args.port else cfg.serial.stlink_serial
    baud = args.baud if args.baud is not None else cfg.serial.baudrate

    # Open the CSV log before touching any hardware so a bad path fails cleanly.
    csv_logger = None
    if args.csv is not None:
        csv_path = _resolve_csv_path(args.csv)
        try:
            csv_logger = TelemetryCsvLogger(
                csv_path,
                wheel_diameter_mm=cfg.dashboard.wheel_diameter_mm,
                final_drive_ratio=cfg.dashboard.final_drive_ratio,
            )
        except OSError as exc:
            print(f"[ERROR] Cannot open CSV log {csv_path}: {exc}", file=sys.stderr)
            sys.exit(1)

    reader = WheelInputReader(cfg.input)
    try:
        reader.open()
    except OSError as exc:
        print(
            f"[ERROR] Failed to open PXN V9 Gen2 device ({reader.dev_path}): {exc}\n"
            "Check USB connection with 'ls -la /dev/input/js*'.",
            file=sys.stderr,
        )
        sys.exit(1)

    sender = UsbSerialSplitSender(
        port=port,
        baudrate=baud,
        stlink_serial=stlink_serial,
        keepalive_sec=1.0 / max(1.0, cfg.serial.keepalive_hz),
        min_interval_sec=1.0 / max(10.0, cfg.serial.max_channel_hz),
        dry_run=args.dry_run,
    )

    if sender.dry_run:
        link_banner = f"Preview only (--dry-run) | Target={sender.port} @ {baud} bps"
    else:
        try:
            sender.open()
            link_banner = f"{sender.port} OPEN @ {baud} 8N1 (3-Channel Split: 'W' / 'A' / 'B')"
        except OSError as exc:
            sender.dry_run = True
            link_banner = f"Serial open failed ({exc}) -> Running in PREVIEW mode"

    publisher = None
    if not args.no_udp:
        dash = cfg.dashboard
        publisher = TelemetryUdpPublisher(
            host=dash.udp_host,
            port=dash.udp_port,
            wheel_diameter_mm=dash.wheel_diameter_mm,
            final_drive_ratio=dash.final_drive_ratio,
        )

    if csv_logger is not None:
        link_banner += f" | CSV -> {csv_logger.path}"

    profile = StepProfile(args.profile_repeat, args.profile) if args.profile else None
    profile_label = ""
    if profile is not None:
        user_notice_init = (f"{profile.message} (~{profile.total_seconds:.0f}s, wheels lifted!)")
    else:
        user_notice_init = ""

    selector = selectors.DefaultSelector()
    selector.register(reader, selectors.EVENT_READ, data="wheel")
    if not sender.dry_run and sender.fileno() >= 0:
        selector.register(sender, selectors.EVENT_READ, data="ecu_rx")
    if sys.stdin.isatty() and not args.stream:
        selector.register(sys.stdin, selectors.EVENT_READ, data="stdin")

    if not args.stream and sys.stdout.isatty():
        sys.stdout.write("\033[2J\033[H")
        sys.stdout.flush()

    start_mono = time.monotonic()
    next_ui_mono = start_mono
    ui_period = 1.0 / 25.0
    user_notice = user_notice_init
    was_load = False

    first_cmd, profile_label = _apply_profile(profile, reader, sender, start_mono)
    sender.send_split_channels(first_cmd, start_mono, force_all=True)

    try:
        with TerminalKeyGuard():
            running = True
            while running:
                now = time.monotonic()
                if args.duration > 0.0 and (now - start_mono) >= args.duration:
                    break

                for key, _ in selector.select(timeout=0.010):
                    if key.data == "wheel":
                        try:
                            reader.poll()
                        except OSError as exc:
                            user_notice = (
                                f"Wheel USB disconnected ({exc})! Sending fail-safe stop."
                            )
                            sender.send_safe_stop_burst(count=4)
                            running = False
                            break
                    elif key.data == "ecu_rx":
                        line = sender.poll_rx_lines()
                        if line and args.stream:
                            print(f"  <- {line}", flush=True)
                        snap = sender.take_new_telemetry()
                        if snap is not None:
                            if publisher is not None:
                                publisher.send(snap)
                            if csv_logger is not None:
                                csv_logger.write(snap, profile_label)
                    elif key.data == "stdin":
                        keep_running, notice = _handle_key_input(
                            sys.stdin.read(1), reader, sender
                        )
                        if notice:
                            user_notice = notice
                        if not keep_running:
                            running = False
                            break

                now = time.monotonic()
                cmd, profile_label = _apply_profile(profile, reader, sender, now)
                if profile is not None:
                    user_notice = profile.message
                    is_load = profile.cue.startswith(">>>")
                    if is_load and not was_load and sys.stdout.isatty():
                        sys.stdout.write("\a")       # terminal bell: LOAD starts now
                    was_load = is_load
                    if profile.finished:
                        sender.send_split_channels(cmd, now, force_all=True)
                        break
                sent_w, sent_a, sent_b = sender.send_split_channels(cmd, now)

                if args.stream and (sent_w or sent_a or sent_b):
                    print(_format_stream_line(cmd, sender, sent_w, sent_a, sent_b), flush=True)

                if not args.stream and sys.stdout.isatty() and now >= next_ui_mono:
                    render_dashboard(
                        reader=reader,
                        sender=sender,
                        cmd=cmd,
                        link_banner=link_banner,
                        user_notice=user_notice,
                        dash_cfg=cfg.dashboard,
                        cue=profile.cue if profile is not None else "",
                    )
                    next_ui_mono = now + ui_period

    except KeyboardInterrupt:
        pass
    finally:
        selector.close()
        if not sender.dry_run:
            sender.send_safe_stop_burst(count=3)
        sender.close()
        if publisher is not None:
            publisher.close()
        reader.close()
        print("\n[STOPPED] Safe stop channel packets sent and controller closed cleanly.")
        if profile is not None:
            print(f"[PROFILE] {profile.message}")
        if csv_logger is not None:
            csv_logger.close()
            print(f"[CSV] {csv_logger.rows} rows -> {csv_logger.path}"
                  + (f" ({csv_logger.errors} write errors)" if csv_logger.errors else ""))


if __name__ == "__main__":
    main()
