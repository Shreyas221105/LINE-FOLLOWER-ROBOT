"""Telemetry state store, derived wheel/PID metrics, event log, and CSV recording."""

from __future__ import annotations

import csv
import io
import math
import time
from collections import deque
from dataclasses import dataclass, field
from datetime import datetime
from typing import Any

from .config import PARAM_SPECS, settings
from .parser import ParsedMessage

ULTRASONIC_OFFSET_MM = 80.0
NOTABLE_PATH_STATES = {
    "SHARP_TURN_90_L",
    "SHARP_TURN_90_R",
    "SHARP_TURN",
    "JUNCTION_PROBE",
    "INTERSECTION",
    "LINE_LOST",
    "OBSTACLE_DETECTED",
    "REVERSING",
    "STOPPED_ALL_BLACK",
}


@dataclass
class EncSample:
    ts_ms: int
    left_enc: int
    right_enc: int


@dataclass
class ErrCrossingSample:
    ts_s: float
    err: float


class RobotStateTracker:
    """Maintains latest STM32 telemetry, confirmed/pending parameters, derived diagnostics, and history."""

    def __init__(self) -> None:
        self.source_mode: str = "hardware"  # "hardware" | "simulator"
        self.connection_state: str = "DISCONNECTED"
        self.connection_detail: str = "Waiting for serial port"
        self.serial_port: str = settings.serial_port
        self.baud_rate: int = settings.baud_rate
        self.port_exists: bool = False
        self.port_is_symlink: bool = False
        self.port_target: str | None = None
        self.port_open: bool = False
        self.reconnect_attempts: int = 0
        self.comm_errors: int = 0
        self.malformed_lines: int = 0
        self.last_rx_wall_ms: int | None = None
        self.last_telemetry_wall_ms: int | None = None
        self.firmware_info: dict[str, Any] = {}
        self.protocol_seen: str | None = None  # "v1_json" | "legacy_text" | None

        # Latest raw STM32 telemetry fields (None means not yet received / unavailable)
        self.telemetry: dict[str, Any] = {
            "version": None,
            "sequence": None,
            "timestamp_ms": None,
            "mode": None,
            "running": None,
            "arming": None,
            "sensors": None,
            "sensor_count": None,
            "error": None,
            "previous_error": None,
            "delta_error": None,
            "kp": None,
            "kd": None,
            "p_term": None,
            "d_term": None,
            "correction": None,
            "base_speed": None,
            "left_req": None,
            "right_req": None,
            "left_pwm": None,
            "right_pwm": None,
            "left_dir": None,
            "right_dir": None,
            "left_enc": None,
            "right_enc": None,
            "sat_l": None,
            "sat_r": None,
            "obstacle_cm": None,
            "obstacle_detected": None,
            "ultra_ok": None,
            "buzzer_active": None,
            "robot_state": None,
        }

        # Firmware-confirmed parameter values (starts empty/unconfirmed until firmware responds!)
        self.confirmed_params: dict[str, float | None] = {k: None for k in PARAM_SPECS}
        self.params_confirmed_at_ms: int | None = None
        # Pending parameter updates keyed by param key
        self.pending_params: dict[str, dict[str, Any]] = {}

        # Derived metrics (explicitly marked as estimated/derived)
        self.derived: dict[str, Any] = {
            "pulses_per_rev": 20.0,
            "wheel_diameter_mm": 65.0,
            "left_rpm": None,
            "right_rpm": None,
            "left_rpm_signed": None,
            "right_rpm_signed": None,
            "rpm_diff": None,
            "left_speed_mm_s": None,
            "right_speed_mm_s": None,
            "left_dist_mm": None,
            "right_dist_mm": None,
            "wheel_sync_status": "UNKNOWN",
            "pwm_diff_pct": None,
            "telemetry_hz": 0.0,
            "oscillation_detected": False,
            "error_zero_crossings_2s": 0,
            "line_centered": None,
            "line_lost": None,
            "intersection_detected": None,
            "heading_deg_est": 0.0,
            "x_mm_est": 0.0,
            "y_mm_est": 0.0,
            "total_distance_mm": 0.0,
            "obstacle_x_mm_est": None,
            "obstacle_y_mm_est": None,
            "schematic_odometry": True,
            "legacy_pd_estimated": False,
            "encoder_note": "Single-channel 20 PPR optical encoders; RPM derived over ~350ms STM32 window.",
        }

        self._rx_timestamps: deque[float] = deque(maxlen=60)
        self._enc_window: deque[EncSample] = deque(maxlen=64)
        self._last_odo_enc: tuple[int, int] | None = None
        self._odo_x_mm: float = 0.0
        self._odo_y_mm: float = 0.0
        self._odo_heading_deg: float = 0.0
        self._total_distance_mm: float = 0.0
        self._last_nonzero_dirs: list[str] = ["FORWARD", "FORWARD"]
        self._last_nonzero_enc_change_ms: int | None = None
        self._err_window: deque[ErrCrossingSample] = deque(maxlen=120)
        self._prev_running: int | None = None
        self._prev_mode: str | None = None
        self._prev_state: str | None = None
        self._prev_dirs: tuple[str | None, str | None] = (None, None)
        self._legacy_prev_err: float = 0.0
        self._legacy_last_err: float = 0.0
        self._event_id: int = 0

        self.path_version: int = 0
        self._next_path_id: int = 1
        self._next_obs_id: int = 1
        self._prev_obstacle_detected: int | None = None
        self._last_path_state: str | None = None
        self._last_path_pose: tuple[float, float, float] | None = None
        self._last_obs_mark_pose: tuple[float, float, float] | None = None
        self._last_obs_mark_cm: float | None = None

        self.events: deque[dict[str, Any]] = deque(maxlen=2000)
        self.history: deque[dict[str, Any]] = deque(maxlen=6000)
        self.path_points: deque[dict[str, Any]] = deque(maxlen=8000)
        self.obstacle_markers: deque[dict[str, Any]] = deque(maxlen=500)
        self.recording_active: bool = False
        self.recording_started_ms: int | None = None
        self.recorded_samples: list[dict[str, Any]] = []

    def now_ms(self) -> int:
        return int(time.time() * 1000)

    def add_event(
        self,
        category: str,
        severity: str,
        message: str,
        details: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        self._event_id += 1
        ev = {
            "id": self._event_id,
            "wall_ms": self.now_ms(),
            "robot_ts_ms": self.telemetry.get("timestamp_ms"),
            "category": category,
            "severity": severity,
            "source_mode": self.source_mode,
            "message": message,
            "details": details or {},
        }
        self.events.append(ev)
        return ev

    def set_connection_state(self, state: str, detail: str) -> None:
        if state != self.connection_state or detail != self.connection_detail:
            prev = self.connection_state
            self.connection_state = state
            self.connection_detail = detail
            if state != prev:
                sev = "INFO"
                if state in ("DISCONNECTED", "ERROR"):
                    sev = "ERROR"
                elif state in ("STALE", "PORT_OPEN_NO_DATA"):
                    sev = "WARN"
                self.add_event("CONNECTION", sev, f"Link state {prev} -> {state}: {detail}")

    def reset_runtime_telemetry(self) -> None:
        """Clear live readings when switching modes or resetting link (never fabricate)."""
        for k in self.telemetry:
            self.telemetry[k] = None
        for k in self.confirmed_params:
            self.confirmed_params[k] = None
        self.params_confirmed_at_ms = None
        self.pending_params.clear()
        self.protocol_seen = None
        self.firmware_info = {}
        self.last_telemetry_wall_ms = None
        self._rx_timestamps.clear()
        self._enc_window.clear()
        self._last_odo_enc = None
        self._err_window.clear()
        self._prev_running = None
        self._prev_mode = None
        self._prev_state = None
        self._prev_dirs = (None, None)
        self._legacy_prev_err = 0.0
        self._legacy_last_err = 0.0
        self.derived.update(
            {
                "left_rpm": None,
                "right_rpm": None,
                "left_rpm_signed": None,
                "right_rpm_signed": None,
                "rpm_diff": None,
                "left_speed_mm_s": None,
                "right_speed_mm_s": None,
                "left_dist_mm": None,
                "right_dist_mm": None,
                "wheel_sync_status": "UNKNOWN",
                "pwm_diff_pct": None,
                "telemetry_hz": 0.0,
                "oscillation_detected": False,
                "error_zero_crossings_2s": 0,
                "line_centered": None,
                "line_lost": None,
                "intersection_detected": None,
                "legacy_pd_estimated": False,
            }
        )
        self.clear_path(log_event=False)

    def clear_path(self, log_event: bool = True) -> None:
        """Reset schematic path trajectory, obstacle markers, and odometry origin to (0, 0)."""
        self._odo_x_mm = 0.0
        self._odo_y_mm = 0.0
        self._odo_heading_deg = 0.0
        self._total_distance_mm = 0.0
        self._last_nonzero_dirs = ["FORWARD", "FORWARD"]
        self.derived["x_mm_est"] = 0.0
        self.derived["y_mm_est"] = 0.0
        self.derived["heading_deg_est"] = 0.0
        self.derived["total_distance_mm"] = 0.0
        self.derived["obstacle_x_mm_est"] = None
        self.derived["obstacle_y_mm_est"] = None

        self.path_points.clear()
        self.obstacle_markers.clear()
        self._next_path_id = 1
        self._next_obs_id = 1
        self._prev_obstacle_detected = None
        self._last_path_state = None
        self._last_path_pose = None
        self._last_obs_mark_pose = None
        self._last_obs_mark_cm = None
        self.path_version += 1
        if log_event:
            self.add_event("SYSTEM", "INFO", "Cleared robot path trace & reset origin to (0, 0)")

    def mark_params_pending(self, values: dict[str, float]) -> None:
        now = self.now_ms()
        for k, val in values.items():
            self.pending_params[k] = {
                "requested": val,
                "sent_at_ms": now,
                "status": "pending",
            }
        self.add_event(
            "PARAM",
            "INFO",
            "Sent parameter update request: " + ", ".join(f"{k}={v}" for k, v in values.items()),
            {"requested": values},
        )

    def check_pending_timeouts(self, timeout_ms: int) -> None:
        if not self.pending_params:
            return
        now = self.now_ms()
        for k, entry in list(self.pending_params.items()):
            if entry["status"] == "pending" and (now - entry["sent_at_ms"]) > timeout_ms:
                entry["status"] = "timeout"
                self.add_event(
                    "PARAM",
                    "WARN",
                    f"Parameter '{k}' update ({entry['requested']}) timed out waiting for STM32 confirmation",
                )

    def _update_frequency(self) -> None:
        now_s = time.monotonic()
        self._rx_timestamps.append(now_s)
        # Drop older than 2 seconds
        while self._rx_timestamps and (now_s - self._rx_timestamps[0]) > 2.0:
            self._rx_timestamps.popleft()
        if len(self._rx_timestamps) >= 2:
            dt = self._rx_timestamps[-1] - self._rx_timestamps[0]
            self.derived["telemetry_hz"] = round((len(self._rx_timestamps) - 1) / dt, 1) if dt > 0 else 0.0
        else:
            self.derived["telemetry_hz"] = 0.0

    def _update_wheel_and_odo(self) -> None:
        ts_ms = self.telemetry.get("timestamp_ms")
        l_enc = self.telemetry.get("left_enc")
        r_enc = self.telemetry.get("right_enc")
        ppr = float(self.derived["pulses_per_rev"] or 20.0)
        diam = float(self.derived["wheel_diameter_mm"] or 65.0)
        mm_per_pulse = math.pi * diam / ppr

        if l_enc is not None and r_enc is not None:
            self.derived["left_dist_mm"] = round(l_enc * mm_per_pulse, 1)
            self.derived["right_dist_mm"] = round(r_enc * mm_per_pulse, 1)

            cur_l_dir = self.telemetry.get("left_dir")
            cur_r_dir = self.telemetry.get("right_dir")
            if cur_l_dir in ("FORWARD", "REVERSE"):
                self._last_nonzero_dirs[0] = cur_l_dir
            if cur_r_dir in ("FORWARD", "REVERSE"):
                self._last_nonzero_dirs[1] = cur_r_dir

            # Handle encoder reset or STM32 reboot
            if self._enc_window:
                last = self._enc_window[-1]
                if l_enc < last.left_enc or r_enc < last.right_enc or (ts_ms is not None and ts_ms < last.ts_ms):
                    self._enc_window.clear()
                    self._last_odo_enc = (l_enc, r_enc)

            # Update schematic differential-drive odometry (0 deg = Forward/+Y, 90 deg = Right/+X)
            if self._last_odo_enc is not None:
                dl_cnt = l_enc - self._last_odo_enc[0]
                dr_cnt = r_enc - self._last_odo_enc[1]
                if dl_cnt >= 0 and dr_cnt >= 0 and (dl_cnt > 0 or dr_cnt > 0):
                    eff_l_dir = cur_l_dir if cur_l_dir in ("FORWARD", "REVERSE") else self._last_nonzero_dirs[0]
                    eff_r_dir = cur_r_dir if cur_r_dir in ("FORWARD", "REVERSE") else self._last_nonzero_dirs[1]
                    l_sign = -1.0 if eff_l_dir == "REVERSE" else 1.0
                    r_sign = -1.0 if eff_r_dir == "REVERSE" else 1.0
                    dl = dl_cnt * mm_per_pulse * l_sign
                    dr = dr_cnt * mm_per_pulse * r_sign
                    dc = 0.5 * (dl + dr)
                    # Robot coordinate frame: err > 0 turns right (clockwise), left wheel faster => dtheta = (dl - dr)/B
                    dtheta_rad = (dl - dr) / max(settings.nominal_wheelbase_mm, 20.0)
                    mid_hdg_rad = math.radians(self._odo_heading_deg) + 0.5 * dtheta_rad
                    self._odo_x_mm += dc * math.sin(mid_hdg_rad)
                    self._odo_y_mm += dc * math.cos(mid_hdg_rad)
                    self._odo_heading_deg = (self._odo_heading_deg + math.degrees(dtheta_rad)) % 360.0
                    self._total_distance_mm += abs(dc)
                    self.derived["x_mm_est"] = round(self._odo_x_mm, 1)
                    self.derived["y_mm_est"] = round(self._odo_y_mm, 1)
                    self.derived["heading_deg_est"] = round(self._odo_heading_deg, 1)
                    self.derived["total_distance_mm"] = round(self._total_distance_mm, 1)
            self._last_odo_enc = (l_enc, r_enc)

            sample_ts = ts_ms if ts_ms is not None else self.now_ms()
            if not self._enc_window or sample_ts > self._enc_window[-1].ts_ms:
                self._enc_window.append(EncSample(sample_ts, l_enc, r_enc))
            # Keep ~400 ms window for low-quantization RPM at 20 PPR
            while len(self._enc_window) > 2 and (sample_ts - self._enc_window[0].ts_ms) > 450:
                self._enc_window.popleft()

            if len(self._enc_window) >= 2:
                first = self._enc_window[0]
                last = self._enc_window[-1]
                dt_ms = last.ts_ms - first.ts_ms
                if dt_ms >= 100:
                    dl_ticks = last.left_enc - first.left_enc
                    dr_ticks = last.right_enc - first.right_enc
                    l_rpm = (dl_ticks / ppr) * (60000.0 / dt_ms)
                    r_rpm = (dr_ticks / ppr) * (60000.0 / dt_ms)
                    l_dir = self.telemetry.get("left_dir")
                    r_dir = self.telemetry.get("right_dir")
                    l_sign = -1.0 if l_dir == "REVERSE" else 1.0
                    r_sign = -1.0 if r_dir == "REVERSE" else 1.0
                    self.derived["left_rpm"] = round(l_rpm, 1)
                    self.derived["right_rpm"] = round(r_rpm, 1)
                    self.derived["left_rpm_signed"] = round(l_rpm * l_sign, 1)
                    self.derived["right_rpm_signed"] = round(r_rpm * r_sign, 1)
                    self.derived["rpm_diff"] = round(l_rpm - r_rpm, 1)
                    self.derived["left_speed_mm_s"] = round((l_rpm / 60.0) * math.pi * diam * l_sign, 1)
                    self.derived["right_speed_mm_s"] = round((r_rpm / 60.0) * math.pi * diam * r_sign, 1)

                    if dl_ticks > 0 or dr_ticks > 0:
                        self._last_nonzero_enc_change_ms = sample_ts

        # Wheel coordination analysis
        l_pwm = self.telemetry.get("left_pwm")
        r_pwm = self.telemetry.get("right_pwm")
        l_rpm = self.derived.get("left_rpm")
        r_rpm = self.derived.get("right_rpm")
        if l_pwm is not None and r_pwm is not None:
            pwm_diff = abs(l_pwm) - abs(r_pwm)
            self.derived["pwm_diff_pct"] = round(l_pwm - r_pwm, 1)
            if abs(l_pwm) < 1.0 and abs(r_pwm) < 1.0 and (l_rpm or 0.0) < 2.0 and (r_rpm or 0.0) < 2.0:
                self.derived["wheel_sync_status"] = "STOPPED"
            elif l_rpm is not None and r_rpm is not None:
                if (abs(l_pwm) >= 40.0 and l_rpm < 2.0) or (abs(r_pwm) >= 40.0 and r_rpm < 2.0):
                    if len(self._enc_window) >= 2 and (self._enc_window[-1].ts_ms - self._enc_window[0].ts_ms) >= 350:
                        self.derived["wheel_sync_status"] = "STALL_SUSPECTED"
                    else:
                        self.derived["wheel_sync_status"] = "STARTING"
                elif abs(pwm_diff) >= 5.0 or (self.telemetry.get("left_dir") != self.telemetry.get("right_dir")):
                    self.derived["wheel_sync_status"] = "DIFFERENTIAL_TURN"
                else:
                    avg_rpm = 0.5 * (l_rpm + r_rpm)
                    tol = max(12.0, 0.15 * avg_rpm)
                    if abs(l_rpm - r_rpm) <= tol:
                        self.derived["wheel_sync_status"] = "SYNCHRONIZED"
                    else:
                        self.derived["wheel_sync_status"] = "ASYMMETRIC_DRIFT"
            else:
                self.derived["wheel_sync_status"] = "WAITING_ENCODERS"

        # Project current front ultrasonic detection coordinate in schematic map frame
        obs_det = self.telemetry.get("obstacle_detected")
        obs_cm = self.telemetry.get("obstacle_cm") if self.telemetry.get("ultra_ok") == 1 else None
        if obs_det == 1:
            range_mm = ULTRASONIC_OFFSET_MM + (float(obs_cm) * 10.0 if obs_cm is not None else 150.0)
            hdg_rad = math.radians(self._odo_heading_deg)
            self.derived["obstacle_x_mm_est"] = round(self._odo_x_mm + range_mm * math.sin(hdg_rad), 1)
            self.derived["obstacle_y_mm_est"] = round(self._odo_y_mm + range_mm * math.cos(hdg_rad), 1)
        else:
            self.derived["obstacle_x_mm_est"] = None
            self.derived["obstacle_y_mm_est"] = None

    def _update_line_diagnostics(self) -> None:
        cnt = self.telemetry.get("sensor_count")
        err = self.telemetry.get("error")
        running = self.telemetry.get("running")
        if cnt is not None:
            self.derived["line_lost"] = cnt == 0
            self.derived["intersection_detected"] = cnt == 8
            self.derived["line_centered"] = cnt > 0 and err is not None and abs(err) <= 1.0
        else:
            self.derived["line_lost"] = None
            self.derived["intersection_detected"] = None
            self.derived["line_centered"] = None

        now_s = time.monotonic()
        if running == 1 and cnt is not None and cnt > 0 and err is not None:
            self._err_window.append(ErrCrossingSample(now_s, float(err)))
        elif running == 0:
            self._err_window.clear()

        while self._err_window and (now_s - self._err_window[0].ts_s) > 2.0:
            self._err_window.popleft()

        crossings = 0
        prev_sign = 0
        for item in self._err_window:
            if abs(item.err) < 0.5:
                continue
            s = 1 if item.err > 0 else -1
            if prev_sign != 0 and s != prev_sign:
                crossings += 1
            prev_sign = s
        self.derived["error_zero_crossings_2s"] = crossings
        self.derived["oscillation_detected"] = crossings >= 5

    def _detect_state_transitions(self) -> None:
        running = self.telemetry.get("running")
        mode = self.telemetry.get("mode")
        state = self.telemetry.get("robot_state")
        dirs = (self.telemetry.get("left_dir"), self.telemetry.get("right_dir"))

        if self._prev_running is not None and running is not None and running != self._prev_running:
            self.add_event(
                "CONTROL",
                "INFO",
                "Robot started" if running == 1 else "Robot stopped",
                {"mode": mode, "state": state},
            )
        if self._prev_mode is not None and mode is not None and mode != self._prev_mode:
            self.add_event("CONTROL", "INFO", f"Mode changed: {self._prev_mode} -> {mode}")

        if self._prev_state is not None and state is not None and state != self._prev_state:
            if state == "LINE_LOST":
                self.add_event("LINE", "WARN", "Line lost (all 8 IR sensors white) — spinning to recover")
            elif self._prev_state == "LINE_LOST" and state in ("LINE_FOLLOWING", "TURNING_LEFT", "TURNING_RIGHT", "SHARP_TURN"):
                self.add_event("LINE", "INFO", f"Line recovered -> {state}")
            elif state == "SHARP_TURN":
                self.add_event("LINE", "INFO", f"Sharp turn detected (error={self.telemetry.get('error')})")
            elif state == "INTERSECTION":
                self.add_event("LINE", "INFO", "Intersection / broad black surface detected (8/8 sensors)")
            elif state == "OBSTACLE_DETECTED":
                self.add_event(
                    "LINE",
                    "WARN",
                    f"Obstacle detected at {self.telemetry.get('obstacle_cm')} cm — forward motion paused",
                )
            elif self._prev_state == "OBSTACLE_DETECTED" and state in ("LINE_FOLLOWING", "TURNING_LEFT", "TURNING_RIGHT"):
                self.add_event("LINE", "INFO", "Obstacle cleared — resuming line following")
            elif state in ("COMMS_TIMEOUT", "STOPPED_ALL_BLACK"):
                self.add_event("CONTROL", "WARN", f"Safety stop triggered: {state}")

        if self._prev_dirs != (None, None) and dirs != self._prev_dirs:
            if dirs[0] != self._prev_dirs[0] and dirs[0] is not None:
                self.add_event("MOTOR", "INFO", f"Left motor direction: {self._prev_dirs[0]} -> {dirs[0]}")
            if dirs[1] != self._prev_dirs[1] and dirs[1] is not None:
                self.add_event("MOTOR", "INFO", f"Right motor direction: {self._prev_dirs[1]} -> {dirs[1]}")

        if running is not None:
            self._prev_running = running
        if mode is not None:
            self._prev_mode = mode
        if state is not None:
            self._prev_state = state
        if dirs[0] is not None or dirs[1] is not None:
            self._prev_dirs = dirs

    def _record_history_point(self) -> None:
        point = {
            "wall_ms": self.now_ms(),
            "robot_ts_ms": self.telemetry.get("timestamp_ms"),
            "sequence": self.telemetry.get("sequence"),
            "mode": self.telemetry.get("mode"),
            "running": self.telemetry.get("running"),
            "robot_state": self.telemetry.get("robot_state"),
            "sensors": self.telemetry.get("sensors"),
            "sensor_count": self.telemetry.get("sensor_count"),
            "error": self.telemetry.get("error"),
            "previous_error": self.telemetry.get("previous_error"),
            "delta_error": self.telemetry.get("delta_error"),
            "kp": self.telemetry.get("kp"),
            "kd": self.telemetry.get("kd"),
            "p_term": self.telemetry.get("p_term"),
            "d_term": self.telemetry.get("d_term"),
            "correction": self.telemetry.get("correction"),
            "base_speed": self.telemetry.get("base_speed"),
            "left_req": self.telemetry.get("left_req"),
            "right_req": self.telemetry.get("right_req"),
            "left_pwm": self.telemetry.get("left_pwm"),
            "right_pwm": self.telemetry.get("right_pwm"),
            "left_dir": self.telemetry.get("left_dir"),
            "right_dir": self.telemetry.get("right_dir"),
            "left_enc": self.telemetry.get("left_enc"),
            "right_enc": self.telemetry.get("right_enc"),
            "obstacle_cm": self.telemetry.get("obstacle_cm"),
            "obstacle_detected": self.telemetry.get("obstacle_detected"),
            "x_mm_est": self.derived.get("x_mm_est"),
            "y_mm_est": self.derived.get("y_mm_est"),
            "heading_deg_est": self.derived.get("heading_deg_est"),
            "obstacle_x_mm_est": self.derived.get("obstacle_x_mm_est"),
            "obstacle_y_mm_est": self.derived.get("obstacle_y_mm_est"),
            "left_rpm": self.derived.get("left_rpm"),
            "right_rpm": self.derived.get("right_rpm"),
        }
        self.history.append(point)
        if self.recording_active:
            self.recorded_samples.append(point)

    def _record_path_and_obstacles(self) -> None:
        wall_ms = self.now_ms()
        ts_ms = self.telemetry.get("timestamp_ms")
        state = self.telemetry.get("robot_state")
        obs_det = 1 if self.telemetry.get("obstacle_detected") == 1 else 0
        obs_cm = self.telemetry.get("obstacle_cm") if self.telemetry.get("ultra_ok") == 1 else None
        obs_x = self.derived.get("obstacle_x_mm_est") if obs_det == 1 else None
        obs_y = self.derived.get("obstacle_y_mm_est") if obs_det == 1 else None

        obs_marker_created: dict[str, Any] | None = None
        if obs_det == 1:
            should_mark_obs = False
            if self._prev_obstacle_detected != 1:
                should_mark_obs = True
            elif self._last_obs_mark_pose is not None:
                lx, ly, lh = self._last_obs_mark_pose
                move_dist = math.hypot(self._odo_x_mm - lx, self._odo_y_mm - ly)
                hdg_diff = abs((self._odo_heading_deg - lh + 180.0) % 360.0 - 180.0)
                cm_diff = abs(float(obs_cm) - self._last_obs_mark_cm) if (obs_cm is not None and self._last_obs_mark_cm is not None) else 0.0
                if move_dist >= 40.0 or hdg_diff >= 12.0 or cm_diff >= 8.0:
                    should_mark_obs = True

            if should_mark_obs:
                obs_id = self._next_obs_id
                self._next_obs_id += 1
                dist_txt = f"{float(obs_cm):.1f} cm" if obs_cm is not None else "unknown dist"
                obs_marker_created = {
                    "id": obs_id,
                    "wall_ms": wall_ms,
                    "robot_ts_ms": ts_ms,
                    "robot_x_mm": round(self._odo_x_mm, 1),
                    "robot_y_mm": round(self._odo_y_mm, 1),
                    "heading_deg": round(self._odo_heading_deg, 1),
                    "obstacle_cm": round(float(obs_cm), 1) if obs_cm is not None else None,
                    "obstacle_x_mm": obs_x,
                    "obstacle_y_mm": obs_y,
                    "robot_state": state,
                    "label": f"OBS #{obs_id} ({dist_txt})",
                }
                self.obstacle_markers.append(obs_marker_created)
                self._last_obs_mark_pose = (self._odo_x_mm, self._odo_y_mm, self._odo_heading_deg)
                self._last_obs_mark_cm = float(obs_cm) if obs_cm is not None else None
        self._prev_obstacle_detected = obs_det

        moved = False
        if self._last_path_pose is None:
            moved = True
        else:
            px, py, ph = self._last_path_pose
            dist = math.hypot(self._odo_x_mm - px, self._odo_y_mm - py)
            hdg_diff = abs((self._odo_heading_deg - ph + 180.0) % 360.0 - 180.0)
            if dist >= 3.0 or hdg_diff >= 2.0:
                moved = True

        notable_state_changed = bool(state and state in NOTABLE_PATH_STATES and state != self._last_path_state)
        self._last_path_state = state

        if not (moved or notable_state_changed or obs_marker_created is not None):
            return

        if obs_marker_created is not None:
            event_mark = "OBSTACLE_DETECTED"
            mark_label = f"{obs_marker_created['label']} @ est ({obs_x}, {obs_y}) mm"
        elif len(self.path_points) == 0:
            event_mark = "START"
            mark_label = "Origin (0, 0)"
        elif notable_state_changed and state is not None:
            event_mark = state
            mark_label = state.replace("_", " ")
        else:
            event_mark = "PATH"
            mark_label = ""

        point = {
            "id": self._next_path_id,
            "wall_ms": wall_ms,
            "robot_ts_ms": ts_ms,
            "sequence": self.telemetry.get("sequence"),
            "event_mark": event_mark,
            "mark_label": mark_label,
            "robot_x_mm": round(self._odo_x_mm, 1),
            "robot_y_mm": round(self._odo_y_mm, 1),
            "heading_deg": round(self._odo_heading_deg, 1),
            "distance_mm": round(self._total_distance_mm, 1),
            "robot_state": state,
            "mode": self.telemetry.get("mode"),
            "left_enc": self.telemetry.get("left_enc"),
            "right_enc": self.telemetry.get("right_enc"),
            "left_pwm": self.telemetry.get("left_pwm"),
            "right_pwm": self.telemetry.get("right_pwm"),
            "obstacle_detected": obs_det,
            "obstacle_cm": round(float(obs_cm), 1) if obs_cm is not None else None,
            "obstacle_x_mm": obs_x,
            "obstacle_y_mm": obs_y,
        }
        self._next_path_id += 1
        self.path_points.append(point)
        self._last_path_pose = (self._odo_x_mm, self._odo_y_mm, self._odo_heading_deg)

    def ingest_message(self, msg: ParsedMessage) -> None:
        now = self.now_ms()
        self.last_rx_wall_ms = now

        if msg.kind == "malformed":
            self.malformed_lines += 1
            if self.malformed_lines <= 5 or self.malformed_lines % 20 == 0:
                self.add_event(
                    "SYSTEM",
                    "WARN",
                    f"Malformed serial frame ({msg.data.get('reason', 'invalid')})",
                    {"raw": msg.raw[:120]},
                )
            return

        if msg.protocol in ("v1_json", "legacy_text"):
            self.protocol_seen = msg.protocol

        if msg.kind == "hello":
            self.firmware_info = dict(msg.data)
            if msg.data.get("ppr"):
                self.derived["pulses_per_rev"] = float(msg.data["ppr"])
            if msg.data.get("wheel_mm"):
                self.derived["wheel_diameter_mm"] = float(msg.data["wheel_mm"])
            self.add_event(
                "SYSTEM",
                "INFO",
                f"STM32 firmware handshake: {msg.data.get('firmware', 'unknown')} (v{msg.data.get('version', 1)})",
            )
            return

        if msg.kind == "params":
            self.params_confirmed_at_ms = now
            for k in PARAM_SPECS:
                if k in msg.data and msg.data[k] is not None:
                    val = float(msg.data[k])
                    self.confirmed_params[k] = val
                    if k in self.pending_params:
                        del self.pending_params[k]
            if msg.data.get("pulses_per_rev"):
                self.derived["pulses_per_rev"] = float(msg.data["pulses_per_rev"])
            if msg.data.get("wheel_diameter_mm"):
                self.derived["wheel_diameter_mm"] = float(msg.data["wheel_diameter_mm"])
            if msg.data.get("running") is not None:
                self.telemetry["running"] = int(msg.data["running"])
            if msg.data.get("mode_name"):
                self.telemetry["mode"] = str(msg.data["mode_name"])
            elif msg.data.get("mode") is not None:
                mode_map = {0: "SENSOR_TEST", 1: "MOTOR_TEST", 2: "ENCODER_TEST", 3: "LINE_FOLLOW"}
                self.telemetry["mode"] = mode_map.get(int(msg.data["mode"]), str(msg.data["mode"]))
            # Also reflect confirmed kp/kd/base_speed if no telemetry has filled them yet
            for tk in ("kp", "kd", "base_speed"):
                if tk in msg.data and msg.data[tk] is not None and self.telemetry.get(tk) is None:
                    self.telemetry[tk] = float(msg.data[tk])
            return

        if msg.kind == "ack":
            ok = bool(msg.data.get("ok", True))
            cmd = str(msg.data.get("cmd", ""))
            detail = str(msg.data.get("detail", ""))
            if not ok:
                self.add_event("PARAM", "ERROR", f"STM32 rejected command '{cmd}': {detail}")
                # Mark pending updates failed if set failed
                if cmd == "set":
                    for k, entry in list(self.pending_params.items()):
                        entry["status"] = "rejected"
            return

        if msg.kind == "event":
            ev_name = str(msg.data.get("event", "EVENT"))
            detail = str(msg.data.get("detail", ""))
            sev = "WARN" if "ABORT" in ev_name or "TIMEOUT" in ev_name else "INFO"
            self.add_event("SYSTEM", sev, f"[{ev_name}] {detail}", msg.data)
            return

        if msg.kind == "telemetry":
            self.last_telemetry_wall_ms = now
            for k, v in msg.data.items():
                if k in self.telemetry:
                    self.telemetry[k] = v

            if msg.protocol == "v1_json":
                self.derived["legacy_pd_estimated"] = False
            elif msg.protocol == "legacy_text":
                self._enrich_legacy_telemetry(update_pd=(msg.data.get("sensors") is not None))

            # Synchronize kp/kd/base_speed confirmed params if telemetry includes them
            for tk in ("kp", "kd", "base_speed"):
                if msg.data.get(tk) is not None:
                    self.confirmed_params[tk] = float(msg.data[tk])

            self._update_frequency()
            self._update_wheel_and_odo()
            self._update_line_diagnostics()
            self._detect_state_transitions()
            self._record_path_and_obstacles()
            self._record_history_point()

    def _enrich_legacy_telemetry(self, update_pd: bool = True) -> None:
        """Estimate PD & motor PWM visuals honestly from confirmed STM32 params when running legacy firmware."""
        self.derived["legacy_pd_estimated"] = True
        running = self.telemetry.get("running")
        mode = self.telemetry.get("mode")
        cnt = self.telemetry.get("sensor_count")
        err = self.telemetry.get("error")
        kp = self.confirmed_params.get("kp")
        kd = self.confirmed_params.get("kd")
        base = self.confirmed_params.get("base_speed")
        min_pwm = self.confirmed_params.get("motor_min_pct") or 45.0

        def map_pwm(req: float) -> tuple[float, float, str]:
            clamped = max(-100.0, min(100.0, req))
            mag = abs(clamped)
            if mag < 1.0:
                return 0.0, 0.0, "STOP"
            mapped = min_pwm + (100.0 - min_pwm) * (mag / 100.0)
            signed = mapped if clamped > 0 else -mapped
            return round(clamped, 1), round(signed, 1), ("FORWARD" if clamped > 0 else "REVERSE")

        if running != 1:
            self.telemetry["p_term"] = 0.0
            self.telemetry["d_term"] = 0.0
            self.telemetry["correction"] = 0.0
            self.telemetry["delta_error"] = 0.0
            self.telemetry["left_req"] = 0.0
            self.telemetry["right_req"] = 0.0
            self.telemetry["left_pwm"] = 0.0
            self.telemetry["right_pwm"] = 0.0
            self.telemetry["left_dir"] = "STOP"
            self.telemetry["right_dir"] = "STOP"
            self.telemetry["robot_state"] = mode if mode in ("SENSOR_TEST", "MOTOR_TEST", "ENCODER_TEST") else "IDLE"
            return

        if update_pd and mode == "LINE_FOLLOW" and cnt is not None and err is not None:
            if cnt == 0:
                self.telemetry["robot_state"] = "LINE_LOST"
                self.telemetry["p_term"] = 0.0
                self.telemetry["d_term"] = 0.0
                self.telemetry["correction"] = 0.0
                self.telemetry["delta_error"] = 0.0
                l_s, r_s = (-40.0, 40.0) if self._legacy_last_err < 0 else (40.0, -40.0)
                self.telemetry["left_req"], self.telemetry["left_pwm"], self.telemetry["left_dir"] = map_pwm(l_s)
                self.telemetry["right_req"], self.telemetry["right_pwm"], self.telemetry["right_dir"] = map_pwm(r_s)
                return

            if kp is not None and kd is not None and base is not None:
                delta_err = err - self._legacy_prev_err
                p_term = kp * err
                d_term = kd * delta_err
                corr = p_term + d_term
                self.telemetry["previous_error"] = round(self._legacy_prev_err, 2)
                self.telemetry["delta_error"] = round(delta_err, 2)
                self.telemetry["p_term"] = round(p_term, 2)
                self.telemetry["d_term"] = round(d_term, 2)
                self.telemetry["correction"] = round(corr, 2)
                self._legacy_prev_err = err
                self._legacy_last_err = err

                l_raw = base + corr
                r_raw = base - corr
                self.telemetry["sat_l"] = 1 if abs(l_raw) > 100.0 else 0
                self.telemetry["sat_r"] = 1 if abs(r_raw) > 100.0 else 0
                self.telemetry["left_req"], self.telemetry["left_pwm"], self.telemetry["left_dir"] = map_pwm(l_raw)
                self.telemetry["right_req"], self.telemetry["right_pwm"], self.telemetry["right_dir"] = map_pwm(r_raw)
                if cnt == 8:
                    self.telemetry["robot_state"] = "INTERSECTION"
                elif abs(err) >= 5.0:
                    self.telemetry["robot_state"] = "SHARP_TURN"
                elif err < -1.0:
                    self.telemetry["robot_state"] = "TURNING_LEFT"
                elif err > 1.0:
                    self.telemetry["robot_state"] = "TURNING_RIGHT"
                else:
                    self.telemetry["robot_state"] = "LINE_FOLLOWING"

    def build_snapshot(self) -> dict[str, Any]:
        now = self.now_ms()
        age_ms = (now - self.last_telemetry_wall_ms) if self.last_telemetry_wall_ms is not None else None
        return {
            "type": "snapshot",
            "server_wall_ms": now,
            "source_mode": self.source_mode,
            "connection": {
                "state": self.connection_state,
                "detail": self.connection_detail,
                "serial_port": self.serial_port,
                "baud_rate": self.baud_rate,
                "port_exists": self.port_exists,
                "port_is_symlink": self.port_is_symlink,
                "port_target": self.port_target,
                "port_open": self.port_open,
                "protocol": self.protocol_seen,
                "firmware": self.firmware_info,
                "last_telemetry_wall_ms": self.last_telemetry_wall_ms,
                "telemetry_age_ms": age_ms,
                "telemetry_hz": self.derived["telemetry_hz"],
                "comm_errors": self.comm_errors,
                "malformed_lines": self.malformed_lines,
                "reconnect_attempts": self.reconnect_attempts,
            },
            "telemetry": dict(self.telemetry),
            "derived": dict(self.derived),
            "params": {
                "confirmed": dict(self.confirmed_params),
                "pending": dict(self.pending_params),
                "confirmed_at_ms": self.params_confirmed_at_ms,
            },
            "recording": {
                "active": self.recording_active,
                "started_ms": self.recording_started_ms,
                "recorded_count": len(self.recorded_samples),
                "history_count": len(self.history),
            },
            "path": {
                "version": self.path_version,
                "point_count": len(self.path_points),
                "obstacle_count": len(self.obstacle_markers),
                "total_distance_mm": round(self._total_distance_mm, 1),
                "recent_points": list(self.path_points)[-25:],
                "recent_obstacles": list(self.obstacle_markers)[-15:],
            },
            "recent_events": list(self.events)[-25:],
        }

    def export_telemetry_csv(self, recorded_only: bool = False) -> str:
        rows = self.recorded_samples if (recorded_only and self.recorded_samples) else list(self.history)
        buf = io.StringIO()
        fieldnames = [
            "wall_ms",
            "robot_ts_ms",
            "sequence",
            "mode",
            "running",
            "robot_state",
            "s1",
            "s2",
            "s3",
            "s4",
            "s5",
            "s6",
            "s7",
            "s8",
            "sensor_count",
            "error",
            "previous_error",
            "delta_error",
            "kp",
            "kd",
            "p_term",
            "d_term",
            "correction",
            "base_speed",
            "left_req",
            "right_req",
            "left_pwm",
            "right_pwm",
            "left_dir",
            "right_dir",
            "left_enc",
            "right_enc",
            "obstacle_cm",
            "obstacle_detected",
            "x_mm_est",
            "y_mm_est",
            "heading_deg_est",
            "obstacle_x_mm_est",
            "obstacle_y_mm_est",
            "left_rpm",
            "right_rpm",
        ]
        writer = csv.DictWriter(buf, fieldnames=fieldnames)
        writer.writeheader()
        for r in rows:
            sensors = r.get("sensors") or [None] * 8
            row = {k: r.get(k) for k in fieldnames if not k.startswith("s") or k in ("sequence", "sensor_count")}
            for i in range(8):
                row[f"s{i + 1}"] = sensors[i] if i < len(sensors) else None
            writer.writerow(row)
        return buf.getvalue()

    def export_path_csv(self) -> str:
        """Export robot trajectory coordinates (mm, heading) with obstacle detection marks."""
        buf = io.StringIO()
        fieldnames = [
            "point_id",
            "wall_ms",
            "wall_time_iso",
            "robot_ts_ms",
            "sequence",
            "event_mark",
            "mark_label",
            "robot_x_mm",
            "robot_y_mm",
            "heading_deg",
            "distance_mm",
            "robot_state",
            "mode",
            "left_enc",
            "right_enc",
            "left_pwm",
            "right_pwm",
            "obstacle_detected",
            "obstacle_cm",
            "obstacle_x_mm",
            "obstacle_y_mm",
        ]
        writer = csv.DictWriter(buf, fieldnames=fieldnames)
        writer.writeheader()
        for pt in self.path_points:
            wall_ms = pt.get("wall_ms")
            wall_iso = (
                datetime.fromtimestamp(wall_ms / 1000.0).isoformat(timespec="milliseconds")
                if isinstance(wall_ms, (int, float))
                else ""
            )
            writer.writerow(
                {
                    "point_id": pt.get("id"),
                    "wall_ms": wall_ms,
                    "wall_time_iso": wall_iso,
                    "robot_ts_ms": pt.get("robot_ts_ms"),
                    "sequence": pt.get("sequence"),
                    "event_mark": pt.get("event_mark"),
                    "mark_label": pt.get("mark_label"),
                    "robot_x_mm": pt.get("robot_x_mm"),
                    "robot_y_mm": pt.get("robot_y_mm"),
                    "heading_deg": pt.get("heading_deg"),
                    "distance_mm": pt.get("distance_mm"),
                    "robot_state": pt.get("robot_state"),
                    "mode": pt.get("mode"),
                    "left_enc": pt.get("left_enc"),
                    "right_enc": pt.get("right_enc"),
                    "left_pwm": pt.get("left_pwm"),
                    "right_pwm": pt.get("right_pwm"),
                    "obstacle_detected": pt.get("obstacle_detected"),
                    "obstacle_cm": pt.get("obstacle_cm"),
                    "obstacle_x_mm": pt.get("obstacle_x_mm"),
                    "obstacle_y_mm": pt.get("obstacle_y_mm"),
                }
            )
        return buf.getvalue()

    def export_events_csv(self) -> str:
        buf = io.StringIO()
        fieldnames = ["id", "wall_ms", "robot_ts_ms", "source_mode", "category", "severity", "message"]
        writer = csv.DictWriter(buf, fieldnames=fieldnames)
        writer.writeheader()
        for ev in self.events:
            writer.writerow({k: ev.get(k) for k in fieldnames})
        return buf.getvalue()
