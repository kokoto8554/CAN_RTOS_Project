#!/usr/bin/env python3
"""Unified unit tests for Jetson_Controller (config, wheel normalization, safety, USB protocol)."""

from __future__ import annotations

import csv
import os
import socket
import tempfile
import time
import unittest

from config import AppConfig
from serial_protocol import (
    CH_ACCEL,
    CH_BRAKE,
    CH_SYSTEM,
    CH_WHEEL,
    SYS_CMD_PWR_OFF,
    SYS_CMD_PWR_ON,
    SYS_FLAG_JETSON_ESTOP,
    SYS_FLAG_SPEED_MODE_REQ,
    SYS_FLAG_WHEEL_CONNECTED,
    RxStreamDemux,
    UsbSerialSplitSender,
    build_system_flags,
    pack_channel_packet,
    unpack_channel_packet,
)
from telemetry import (
    ECU_ESTOP,
    ECU_OFF,
    ECU_RUN,
    TLM_FIELD_COUNT,
    TLM_FIELD_PWM_PCT,
    TLM_FIELD_RPM_X10,
    TLM_FLAG_HW_ESTOP,
    TLM_FLAG_MOTOR_ENABLE,
    TLM_FLAG_MOTOR_FB_FRESH,
    TLM_FLAG_SPEED_MODE,
    TelemetryCsvLogger,
    TelemetrySnapshot,
    TelemetryUdpPublisher,
    decode_telemetry_frame,
    decode_udp,
    encode_udp,
    pack_telemetry_cycle,
    pack_telemetry_frame,
    rpm_to_kmh,
)
import disturbance_analysis
from dataclasses import replace
from drive_profile import StepProfile
from wheel_reader import (
    JS_EVENT_BUTTON,
    JS_EVENT_INIT,
    JS_EVENT_STRUCT,
    ControlCommand,
    WheelInputReader,
    compute_control_command,
    normalize_bipolar_axis,
    normalize_unipolar_pedal,
)


class TestJetsonController(unittest.TestCase):
    def setUp(self) -> None:
        cfg_path = os.path.join(
            os.path.dirname(os.path.abspath(__file__)), "controller_config.json"
        )
        self.app_cfg = AppConfig.from_json(cfg_path)
        self.cfg = self.app_cfg.input

    def test_config_axes_and_serial_loaded(self) -> None:
        self.assertEqual(self.cfg.steering_axis, 0)
        self.assertEqual(self.cfg.throttle_axis, 2)
        self.assertEqual(self.cfg.brake_axis, 5)
        self.assertEqual(self.app_cfg.serial.baudrate, 115200)
        self.assertTrue(bool(self.app_cfg.serial.stlink_serial))

    def test_steering_deadzone_and_full_scale(self) -> None:
        self.assertEqual(normalize_bipolar_axis(0, deadzone_pct=2.0), 0)
        self.assertEqual(normalize_bipolar_axis(300, deadzone_pct=2.0), 0)
        self.assertEqual(normalize_bipolar_axis(-300, deadzone_pct=2.0), 0)
        self.assertEqual(normalize_bipolar_axis(-32767, deadzone_pct=2.0), -1000)
        self.assertEqual(normalize_bipolar_axis(32767, deadzone_pct=2.0), 1000)

    def test_pedal_normalization_bounds(self) -> None:
        self.assertEqual(normalize_unipolar_pedal(-32767), 0)
        self.assertEqual(normalize_unipolar_pedal(-32000), 0)
        self.assertEqual(normalize_unipolar_pedal(32767), 1000)
        self.assertEqual(
            normalize_unipolar_pedal(0, bottom_deadzone_pct=0.0, top_deadzone_pct=0.0),
            500,
        )

    def test_brake_override_cuts_throttle(self) -> None:
        cmd = compute_control_command(
            raw_steering=0,
            raw_throttle=32767,
            raw_brake=0,
            cfg=self.cfg,
        )
        self.assertEqual(cmd.throttle_permille, 0)
        self.assertGreater(cmd.brake_permille, 400)
        self.assertTrue(cmd.brake_override_active)

    def test_estop_and_disconnect_failsafe(self) -> None:
        cmd_estop = compute_control_command(
            raw_steering=15000,
            raw_throttle=32767,
            raw_brake=-32767,
            cfg=self.cfg,
            estop_active=True,
        )
        self.assertEqual(cmd_estop.throttle_permille, 0)
        self.assertEqual(cmd_estop.brake_permille, 1000)
        self.assertTrue(cmd_estop.estop_active)

        cmd_disc = compute_control_command(
            raw_steering=15000,
            raw_throttle=32767,
            raw_brake=-32767,
            cfg=self.cfg,
            connected=False,
        )
        self.assertEqual((cmd_disc.steer_permille, cmd_disc.throttle_permille, cmd_disc.brake_permille), (0, 0, 1000))
        self.assertFalse(cmd_disc.connected)

    def test_speed_mode_request_flag(self) -> None:
        cmd = ControlCommand(0, -32767, -32767, 0, 0, 0, connected=True, speed_mode_req=True)
        self.assertEqual(build_system_flags(cmd), SYS_FLAG_WHEEL_CONNECTED | SYS_FLAG_SPEED_MODE_REQ)
        # The request survives a wheel disconnect (fail-safe still cuts throttle)
        disc = compute_control_command(0, 32767, -32767, self.cfg, connected=False,
                                       speed_mode_req=True)
        self.assertTrue(disc.speed_mode_req)
        self.assertEqual((disc.throttle_permille, disc.brake_permille), (0, 1000))

    def test_mode_button_toggles_request_on_press_only(self) -> None:
        reader = WheelInputReader(self.cfg)
        r_fd, w_fd = os.pipe()
        os.set_blocking(r_fd, False)
        reader.fd, reader._connected = r_fd, True
        btn = self.cfg.mode_button
        try:
            events = [
                JS_EVENT_STRUCT.pack(0, 0, JS_EVENT_BUTTON | JS_EVENT_INIT, btn),  # startup state
                JS_EVENT_STRUCT.pack(1, 1, JS_EVENT_BUTTON, btn),                  # press -> ON
                JS_EVENT_STRUCT.pack(2, 0, JS_EVENT_BUTTON, btn),                  # release
                JS_EVENT_STRUCT.pack(3, 1, JS_EVENT_BUTTON, btn + 1),              # other button
            ]
            os.write(w_fd, b"".join(events))
            self.assertTrue(reader.poll())
            self.assertTrue(reader.get_command().speed_mode_req)
            os.write(w_fd, JS_EVENT_STRUCT.pack(4, 1, JS_EVENT_BUTTON, btn))       # press -> OFF
            reader.poll()
            self.assertFalse(reader.speed_mode_req)
        finally:
            reader.close()
            os.close(w_fd)

    def test_pack_unpack_channels_and_checksum(self) -> None:
        for val in (-1000, -345, 0, 512, 1000):
            pkt = pack_channel_packet(CH_WHEEL, val, seq=42)
            self.assertEqual(len(pkt), 6)
            dec = unpack_channel_packet(pkt)
            self.assertEqual((dec.channel, dec.value, dec.seq), ("W", val, 42))

        dec_a = unpack_channel_packet(pack_channel_packet(CH_ACCEL, 750, seq=7))
        dec_b = unpack_channel_packet(pack_channel_packet(CH_BRAKE, 250, seq=8))
        self.assertEqual((dec_a.channel, dec_a.value, dec_a.seq), ("A", 750, 7))
        self.assertEqual((dec_b.channel, dec_b.value, dec_b.seq), ("B", 250, 8))

        corrupted = bytearray(pack_channel_packet(CH_WHEEL, -500, seq=1))
        corrupted[2] ^= 0x01
        with self.assertRaises(ValueError):
            unpack_channel_packet(bytes(corrupted))

    def test_independent_channel_triggers(self) -> None:
        sender = UsbSerialSplitSender(dry_run=True, keepalive_sec=1.0, min_interval_sec=0.01)
        cmd0 = ControlCommand(0, -32767, -32767, 0, 0, 0)
        self.assertEqual(sender.send_split_channels(cmd0, now_mono=1.0, force_all=True), (True, True, True))

        cmd_w = ControlCommand(10000, -32767, -32767, 300, 0, 0)
        self.assertEqual(sender.send_split_channels(cmd_w, now_mono=1.02), (True, False, False))

        cmd_a = ControlCommand(10000, 0, -32767, 300, 500, 0)
        self.assertEqual(sender.send_split_channels(cmd_a, now_mono=1.04), (False, True, False))

        cmd_b = ControlCommand(10000, -32767, 0, 300, 500, 600)
        self.assertEqual(sender.send_split_channels(cmd_b, now_mono=1.06), (False, False, True))

    def test_system_flags_and_ecu_power_toggle(self) -> None:
        sender = UsbSerialSplitSender(dry_run=True)
        cmd = ControlCommand(0, -32767, -32767, 0, 0, 0, connected=True, estop_active=False)
        self.assertEqual(build_system_flags(cmd), SYS_FLAG_WHEEL_CONNECTED)
        self.assertEqual(
            build_system_flags(cmd, SYS_CMD_PWR_ON),
            SYS_FLAG_WHEEL_CONNECTED | SYS_CMD_PWR_ON,
        )

        sender.last_ecu_line = "[INPUT_ECU] st=OFF en=0"
        self.assertFalse(sender.is_ecu_powered)
        self.assertTrue(sender.send_ecu_power_toggle(cmd, now_mono=1.0))
        dec_on = unpack_channel_packet(sender.last_packets[CH_SYSTEM])
        self.assertEqual(dec_on.value, SYS_FLAG_WHEEL_CONNECTED | SYS_CMD_PWR_ON)

        sender.last_ecu_line = "[INPUT_ECU] st=FAULT en=0"
        self.assertTrue(sender.is_ecu_powered)
        self.assertFalse(sender.send_ecu_power_toggle(cmd, now_mono=1.1))
        dec_off = unpack_channel_packet(sender.last_packets[CH_SYSTEM])
        self.assertEqual(dec_off.value, SYS_FLAG_WHEEL_CONNECTED | SYS_CMD_PWR_OFF)

        cmd_estop = ControlCommand(0, -32767, 32767, 0, 0, 1000, connected=True, estop_active=True)
        self.assertEqual(
            build_system_flags(cmd_estop),
            SYS_FLAG_WHEEL_CONNECTED | SYS_FLAG_JETSON_ESTOP,
        )


class TestTelemetry(unittest.TestCase):
    def test_telemetry_frame_roundtrip_keeps_sign(self) -> None:
        for val in (-32768, -1234, -1, 0, 1, 2570, 32767):
            frame = pack_telemetry_frame(TLM_FIELD_RPM_X10, val)
            self.assertEqual(len(frame), 6)
            self.assertEqual(decode_telemetry_frame(frame), (TLM_FIELD_RPM_X10, val))
        bad = bytearray(pack_telemetry_frame(TLM_FIELD_RPM_X10, 100))
        bad[3] ^= 0x10
        self.assertIsNone(decode_telemetry_frame(bytes(bad)))
        # Control channels are not telemetry even with a valid checksum
        self.assertIsNone(decode_telemetry_frame(pack_channel_packet(CH_WHEEL, 5, 0)))

    def test_demux_mixed_text_and_frames(self) -> None:
        # rpm_x10 = 0x0A0A puts '\n' bytes inside the binary payload
        cycle = pack_telemetry_cycle(0x0A0A, -42, -300, 0, 1000, ECU_RUN,
                                     TLM_FLAG_MOTOR_ENABLE | TLM_FLAG_MOTOR_FB_FRESH)
        stream = (
            b"[INPUT_ECU] st=RUN en=1\r\n"
            + cycle
            + b"\xaa\x00garbage"              # stray SOF must be dropped, text kept
            + b" tail\r\n"
        )
        demux = RxStreamDemux()
        # Feed one byte at a time to exercise frames split across reads
        lines, frames = [], []
        for i in range(len(stream)):
            ln, fr = demux.feed(stream[i : i + 1])
            lines += ln
            frames += fr
        self.assertEqual(lines[0], "[INPUT_ECU] st=RUN en=1")
        self.assertEqual(len(lines), 2)
        self.assertIn("garbage tail", lines[1])
        self.assertEqual([f for f, _ in frames], list(range(TLM_FIELD_COUNT)))
        self.assertEqual(frames[TLM_FIELD_RPM_X10][1], 0x0A0A)
        self.assertEqual(frames[TLM_FIELD_PWM_PCT][1], -42)

    def test_sender_assembles_snapshot_and_ecu_power(self) -> None:
        sender = UsbSerialSplitSender(dry_run=True)
        sender.last_ecu_line = "[INPUT_ECU] st=RUN en=1"  # stale text says ON
        line = sender.feed_rx_bytes(
            pack_telemetry_cycle(-1234, -55, 400, 600, 0, ECU_OFF, 0) + b"hello\n"
        )
        self.assertEqual(line, "hello")
        snap = sender.take_new_telemetry()
        self.assertIsNotNone(snap)
        assert snap is not None
        self.assertAlmostEqual(snap.rpm, -123.4)
        self.assertEqual(
            (snap.pwm_pct, snap.steer_permille, snap.accel_permille, snap.brake_permille),
            (-55, 400, 600, 0),
        )
        self.assertFalse(snap.motor_fb_fresh)
        self.assertIsNone(sender.take_new_telemetry())
        # Fresh binary telemetry wins over the text tag
        self.assertFalse(sender.is_ecu_powered)

        sender.feed_rx_bytes(pack_telemetry_cycle(0, 0, 0, 0, 0, ECU_ESTOP, TLM_FLAG_HW_ESTOP))
        snap2 = sender.take_new_telemetry()
        assert snap2 is not None
        self.assertEqual(snap2.ecu_name, "E-STOP")
        self.assertTrue(snap2.hw_estop)
        self.assertTrue(sender.is_ecu_powered)

        # Stale telemetry falls back to the text log
        sender.latest_telemetry = TelemetrySnapshot(ecu_state=ECU_OFF, mono=time.monotonic() - 5.0)
        sender.last_ecu_line = "[INPUT_ECU] st=RUN en=1"
        self.assertTrue(sender.is_ecu_powered)

    def test_speed_mode_telemetry_fields(self) -> None:
        sender = UsbSerialSplitSender(dry_run=True)
        flags = TLM_FLAG_MOTOR_ENABLE | TLM_FLAG_MOTOR_FB_FRESH | TLM_FLAG_SPEED_MODE
        sender.feed_rx_bytes(pack_telemetry_cycle(1500, 37, 0, 500, 0, ECU_RUN, flags,
                                                  target_rpm_x10=1500))
        snap = sender.take_new_telemetry()
        assert snap is not None
        self.assertTrue(snap.speed_mode)
        self.assertAlmostEqual(snap.target_rpm, 150.0)
        msg = decode_udp(encode_udp(snap, kmh=0.5))
        assert msg is not None
        self.assertTrue(msg["speed_mode"])
        self.assertEqual(msg["target_rpm"], 150.0)
        # Open loop: flag clear, target 0
        sender.feed_rx_bytes(pack_telemetry_cycle(0, 0, 0, 0, 0, ECU_RUN, TLM_FLAG_MOTOR_FB_FRESH))
        snap2 = sender.take_new_telemetry()
        assert snap2 is not None
        self.assertFalse(snap2.speed_mode)
        self.assertEqual(snap2.target_rpm, 0.0)

    def test_rpm_to_kmh(self) -> None:
        # 100 rpm on a 100 mm wheel: 0.1*pi m/rev * 100 rev/min * 60 = 1.885 km/h
        self.assertAlmostEqual(rpm_to_kmh(100.0, 100.0), 1.88496, places=4)
        self.assertAlmostEqual(rpm_to_kmh(-100.0, 100.0), -1.88496, places=4)
        self.assertAlmostEqual(rpm_to_kmh(100.0, 100.0, final_drive_ratio=2.0), 0.94248, places=4)
        self.assertEqual(rpm_to_kmh(100.0, 0.0), 0.0)

    def test_udp_roundtrip_and_publisher(self) -> None:
        snap = TelemetrySnapshot(rpm=-87.5, pwm_pct=-30, steer_permille=-250, accel_permille=0,
                                 brake_permille=300, ecu_state=ECU_RUN,
                                 flags=TLM_FLAG_MOTOR_ENABLE | TLM_FLAG_MOTOR_FB_FRESH)
        msg = decode_udp(encode_udp(snap, kmh=-1.23, seq=9))
        assert msg is not None
        self.assertEqual((msg["rpm"], msg["kmh"], msg["ecu"], msg["seq"]), (-87.5, -1.23, "RUN", 9))
        self.assertTrue(msg["motor_en"] and msg["motor_fresh"])
        self.assertIsNone(decode_udp(b"not json"))
        self.assertIsNone(decode_udp(b'{"v":99,"rpm":1,"kmh":1}'))

        rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rx.bind(("127.0.0.1", 0))
        rx.settimeout(1.0)
        pub = TelemetryUdpPublisher(port=rx.getsockname()[1], wheel_diameter_mm=100.0)
        try:
            pub.send(TelemetrySnapshot(rpm=100.0, ecu_state=ECU_RUN))
            got = decode_udp(rx.recv(2048))
        finally:
            pub.close()
            rx.close()
        assert got is not None
        self.assertAlmostEqual(got["kmh"], 1.88, places=2)

    def test_csv_logger_rows_and_relative_time(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "log.csv")
            log = TelemetryCsvLogger(path, wheel_diameter_mm=100.0)
            log.write(TelemetrySnapshot(rpm=0.0, ecu_state=ECU_OFF, mono=50.0))
            log.write(TelemetrySnapshot(rpm=-100.0, pwm_pct=-40, accel_permille=500,
                                        ecu_state=ECU_RUN, flags=TLM_FLAG_MOTOR_ENABLE,
                                        mono=50.05))
            log.close()
            log.write(TelemetrySnapshot(mono=51.0))  # after close: ignored, no raise
            with open(path, newline="") as f:
                rows = list(csv.DictReader(f))
        self.assertEqual(log.rows, 2)
        self.assertEqual(list(rows[0].keys()), list(TelemetryCsvLogger.COLUMNS))
        self.assertEqual((rows[0]["t_s"], rows[0]["ecu"]), ("0.000", "OFF"))
        r = rows[1]
        self.assertEqual((r["t_s"], r["ecu"], r["motor_en"]), ("0.050", "RUN", "1"))
        self.assertEqual((r["pwm_pct"], r["accel"], r["rpm"]), ("-40", "500", "-100.0"))
        self.assertAlmostEqual(float(r["kmh"]), -1.885, places=3)

    def test_dashboard_config_loaded(self) -> None:
        cfg_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "controller_config.json")
        dash = AppConfig.from_json(cfg_path).dashboard
        self.assertEqual(dash.udp_host, "127.0.0.1")
        self.assertGreater(dash.wheel_diameter_mm, 0.0)
        self.assertEqual(dash.stale_timeout_ms, 500)


class TestDriveProfile(unittest.TestCase):
    def _snap(self, now, speed_mode=False, rpm=0.0, state=ECU_RUN):
        flags = TLM_FLAG_MOTOR_ENABLE | TLM_FLAG_MOTOR_FB_FRESH | (TLM_FLAG_SPEED_MODE if speed_mode else 0)
        return TelemetrySnapshot(rpm=rpm, ecu_state=state, flags=flags, mono=now)

    def _driver(self, brake=0, estop=False):
        return ControlCommand(0, -32767, -32767, 123, 0, brake, connected=True, estop_active=estop)

    def test_runs_open_then_pi_blocks_with_same_steps(self) -> None:
        prof = StepProfile(repeat=1)
        cmd, label = prof.step(self._driver(), None, 0.0)          # no telemetry yet
        self.assertEqual((cmd.throttle_permille, label), (0, "wait-run"))
        cmd, _ = prof.step(self._driver(), self._snap(1.0), 1.0)    # RUN -> switch to OPEN
        self.assertFalse(cmd.speed_mode_req)
        self.assertEqual(cmd.steer_permille, 123)                  # steering stays manual
        cmd, label = prof.step(self._driver(), self._snap(1.1), 1.1)  # OPEN reported & stopped
        self.assertEqual(label, "OPEN-settle")
        cmd, label = prof.step(self._driver(), self._snap(3.2), 3.2)
        self.assertEqual((label, cmd.throttle_permille, cmd.brake_permille), ("OPEN-accel30", 300, 0))
        cmd, label = prof.step(self._driver(), self._snap(9.2), 9.2)
        self.assertEqual((label, cmd.throttle_permille, cmd.brake_permille), ("OPEN-brake30", 0, 300))
        # Jump to the end of the OPEN block -> PI switch requested, waits for the Motor ECU
        end_open = 1.1 + 2.0 + 3 * (6.0 + 1.5 + 2.5)
        cmd, label = prof.step(self._driver(), self._snap(end_open + 0.01), end_open + 0.01)
        self.assertEqual(label, "PI-switch")
        self.assertTrue(cmd.speed_mode_req)
        cmd, label = prof.step(self._driver(), self._snap(end_open + 0.2, speed_mode=True), end_open + 0.2)
        self.assertEqual(label, "PI-settle")
        t = end_open + 0.2 + 2.0 + 6.0 + 1.5 + 2.5 + 0.1
        cmd, label = prof.step(self._driver(), self._snap(t, speed_mode=True), t)
        self.assertEqual((label, cmd.throttle_permille, cmd.speed_mode_req), ("PI-accel60", 600, True))
        t_end = end_open + 0.2 + 2.0 + 3 * 10.0 + 0.1
        cmd, label = prof.step(self._driver(), self._snap(t_end, speed_mode=True), t_end)
        self.assertTrue(prof.finished)
        self.assertEqual((prof.phase, cmd.throttle_permille), ("DONE", 0))

    def test_aborts_on_takeover_and_lost_telemetry(self) -> None:
        for bad, expect in (
            (lambda p: p.step(self._driver(estop=True), self._snap(5.0), 5.0), "E-Stop"),
            (lambda p: p.step(self._driver(brake=400), self._snap(5.0), 5.0), "brake pedal"),
            (lambda p: p.step(self._driver(), self._snap(4.0), 5.0), "telemetry lost"),
            (lambda p: p.step(self._driver(), self._snap(5.0, state=ECU_ESTOP), 5.0), "left RUN"),
        ):
            prof = StepProfile()
            prof.step(self._driver(), self._snap(1.0), 1.0)
            prof.step(self._driver(), self._snap(1.1), 1.1)
            prof.step(self._driver(), self._snap(3.5), 3.5)        # accelerating
            cmd, _ = bad(prof)
            self.assertEqual(prof.phase, "ABORTED", expect)
            self.assertIn(expect, prof.message)
            self.assertEqual(cmd.throttle_permille, 0)

    def test_cruise_holds_accel_through_load_cues(self) -> None:
        prof = StepProfile(repeat=1, kind="cruise")
        prof.step(self._driver(), self._snap(1.0), 1.0)
        prof.step(self._driver(), self._snap(1.1), 1.1)                 # OPEN-settle
        seen = []
        t = 1.1 + 2.0 + 0.05
        while t < 1.1 + 2.0 + 5.0 + 5 * 9.0:
            cmd, label = prof.step(self._driver(), self._snap(t), t)
            self.assertEqual((cmd.throttle_permille, cmd.brake_permille), (500, 0), label)
            if not seen or seen[-1] != label:
                seen.append(label)
            t += 0.5
        self.assertEqual(seen[:4], ["OPEN-cruise-warmup", "OPEN-cruise-LOAD1",
                                    "OPEN-cruise-FREE1", "OPEN-cruise-LOAD2"])
        self.assertEqual(seen[-1], "OPEN-cruise-FREE5")
        cmd, label = prof.step(self._driver(), self._snap(t + 0.1), t + 0.1)
        self.assertEqual((label, cmd.throttle_permille), ("OPEN-cruise-brake", 0))
        with self.assertRaises(ValueError):
            StepProfile(kind="nope")

    def test_demo_waits_for_driver_mode_press_before_pi(self) -> None:
        prof = StepProfile(kind="demo")
        prof.step(self._driver(), self._snap(1.0), 1.0)
        prof.step(self._driver(), self._snap(1.1), 1.1)                 # OPEN-settle
        cmd, label = prof.step(self._driver(), self._snap(3.2), 3.2)
        self.assertEqual((label, cmd.throttle_permille), ("OPEN-cruise-warmup", 500))
        end_open = 1.1 + 2.0 + 5.0 + 2 * 9.0 + 1.5 + 2.5               # 2 events only
        cmd, label = prof.step(self._driver(), self._snap(end_open - 3.0), end_open - 3.0)
        self.assertEqual(label, "OPEN-cruise-brake")
        # Block done: waits (well past the auto-switch timeout) without requesting PI
        for t in (end_open + 0.1, end_open + 30.0):
            cmd, label = prof.step(self._driver(), self._snap(t), t)
            self.assertEqual(label, "PI-wait-driver")
            self.assertFalse(cmd.speed_mode_req)
            self.assertEqual(cmd.throttle_permille, 0)
            self.assertIn("MODE", prof.cue)
        # Driver presses MODE ([m]) -> PI requested, then runs once the ECU reports PI
        pressed = replace(self._driver(), speed_mode_req=True)
        t = end_open + 31.0
        cmd, label = prof.step(pressed, self._snap(t), t)
        self.assertEqual(label, "PI-switch")
        self.assertTrue(cmd.speed_mode_req)
        cmd, label = prof.step(pressed, self._snap(t + 0.2, speed_mode=True), t + 0.2)
        self.assertEqual(label, "PI-settle")
        t2 = t + 0.2 + 2.0 + 5.0 + 0.1
        cmd, label = prof.step(pressed, self._snap(t2, speed_mode=True), t2)
        self.assertEqual((label, cmd.throttle_permille, cmd.speed_mode_req),
                         ("PI-cruise-LOAD1", 500, True))
        self.assertIn("1/2", prof.cue)

    def test_mode_switch_timeout_aborts(self) -> None:
        prof = StepProfile()
        prof.step(self._driver(), self._snap(1.0), 1.0)
        prof.step(self._driver(), self._snap(2.0, rpm=50.0), 2.0)  # still rolling
        prof.step(self._driver(), self._snap(6.5, rpm=50.0), 6.5)
        self.assertEqual(prof.phase, "ABORTED")


class TestDisturbanceAnalysis(unittest.TestCase):
    """Scripted 10 Hz cruise logs: friction on at t=5 s, off at t=8 s."""

    def _write(self, rows) -> str:
        fd, path = tempfile.mkstemp(suffix=".csv")
        os.close(fd)
        self.addCleanup(os.remove, path)
        with open(path, "w", newline="", encoding="ascii") as f:
            w = csv.writer(f)
            w.writerow(TelemetryCsvLogger.COLUMNS)
            for t, pi, pwm, target, rpm in rows:
                w.writerow((f"{t:.3f}", "RUN", 1, 1, 0, 0, int(pi), 0, 0, 500, 0, pwm,
                            f"{target:.1f}", f"{rpm:.1f}", "0", ""))
        return path

    def test_open_loop_sag_without_overshoot(self) -> None:
        rows = []
        for k in range(130):
            t = k * 0.1
            rpm = 150.0 if 5.0 <= t < 8.0 else 250.0 + (k % 2)
            rows.append((t, False, 60, 0.0, rpm))
        events = disturbance_analysis.analyze(self._write(rows), "x", 0.15, 0.10)
        self.assertEqual(len(events), 1)
        ev = events[0]
        self.assertEqual(ev.mode, "OPEN")
        self.assertAlmostEqual(ev.m["sag_pct"], 40.0, delta=1.0)
        self.assertLess(ev.m["over_pct"], 1.0)  # only the +-1 rpm noise
        self.assertTrue(ev.complete)

    def test_pi_recovered_under_load_is_not_settled_until_surge_measured(self) -> None:
        rows = []
        for k in range(160):
            t = k * 0.1
            if t < 5.0:
                pwm, rpm = 60, 250.0 + (k % 2)
            elif t < 5.5:
                pwm, rpm = 70, 170.0           # dip
            elif t < 8.0:
                pwm, rpm = 78, 250.0 + (k % 2)  # speed recovered, duty wound up
            elif t < 9.0:
                pwm, rpm = 70, 320.0           # friction removed: surge
            else:
                pwm, rpm = 61, 252.0 + (k % 2)
            rows.append((t, True, pwm, 250.0, rpm))
        events = disturbance_analysis.analyze(self._write(rows), "x", 0.15, 0.10)
        self.assertEqual(len(events), 1)
        ev = events[0]
        self.assertEqual(ev.mode, "PI")
        self.assertEqual(ev.ref, 250.0)
        self.assertAlmostEqual(ev.m["over_pct"], 28.0, delta=0.5)
        self.assertAlmostEqual(ev.m["over_s"], 1.0, delta=0.15)
        self.assertEqual(ev.m["pwm_peak"], 78.0)
        self.assertTrue(ev.complete)


if __name__ == "__main__":
    unittest.main()
