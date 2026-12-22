"""Standalone physics-faithful STM32 robot simulator (explicitly separated from hardware mode)."""

from __future__ import annotations

import json
import math
import time
from typing import Callable

from .config import PARAM_SPECS

IR_WEIGHTS = [-7.0, -5.0, -3.0, -1.0, 1.0, 3.0, 5.0, 7.0]
# Sensor physical positions across bar in mm (centered at 0, 8mm spacing)
SENSOR_OFFSETS_MM = [-28.0, -20.0, -12.0, -4.0, 4.0, 12.0, 20.0, 28.0]


class RobotSimulator:
    """Simulates STM32G474RE firmware behavior, L298N motor deadzone, 20 PPR encoders, and RLS08 IR array."""

    def __init__(self, emit_line: Callable[[str], None]) -> None:
        self._emit = emit_line
        self.reset_firmware()

    def reset_firmware(self) -> None:
        self._boot_mono = time.monotonic()
        self.mode: int = 3  # MODE_RUN
        self.running: int = 0
        self.arming_until_ms: int = 0
        self.seq: int = 0

        # Parameters matching Core/Src/main.c defaults
        self.params: dict[str, float] = {k: spec.default for k, spec in PARAM_SPECS.items()}

        # Plant state (2D track-relative lateral offset & heading error)
        self.track_s_mm: float = 0.0
        self.lateral_err_mm: float = 0.0  # > 0 => line is to the right of robot center
        self.heading_err_rad: float = 0.0
        self.prev_err: float = 0.0
        self.last_err: float = 0.0

        self.left_enc_f: float = 0.0
        self.right_enc_f: float = 0.0
        self.left_enc: int = 0
        self.right_enc: int = 0

        self.left_req: float = 0.0
        self.right_req: float = 0.0
        self.left_pwm: float = 0.0
        self.right_pwm: float = 0.0
        self.left_dir: str = "STOP"
        self.right_dir: str = "STOP"
        self.sat_l: int = 0
        self.sat_r: int = 0
        self.robot_state: str = "IDLE"

        self.sensors: list[int] = [0, 0, 0, 1, 1, 0, 0, 0]
        self.sensor_count: int = 2
        self.error: float = 0.0
        self.delta_error: float = 0.0
        self.p_term: float = 0.0
        self.d_term: float = 0.0
        self.correction: float = 0.0
        self.eff_base_speed: float = self.params["base_speed"]

        self._last_step_s: float = time.monotonic()
        self._last_telem_s: float = 0.0
        self._motor_test_step: int = 0
        self._motor_test_until_s: float = 0.0
        self._motor_test_active: bool = False
        self._motor_test_side: str = "NONE"
        self.manual_left_pct: float = 0.0
        self.manual_right_pct: float = 0.0
        self.turn90_dir: int = 0
        self.turn90_start_ms: int = 0
        self.junc_dir: int = 0
        self.junc_start_ms: int = 0
        self.junc_ignore_until_ms: int = 0
        self.sim_obstacle_cm: float | None = 115.0
        self.obstacle_detected: int = 0
        self.buzzer_active: int = 0
        self.buzzer_test_until_ms: int = 0

    def _ts_ms(self) -> int:
        return int((time.monotonic() - self._boot_mono) * 1000.0)

    def emit_hello_and_params(self) -> None:
        self._emit(
            json.dumps(
                {
                    "type": "hello",
                    "version": 1,
                    "firmware": "sim_line_followy_g474",
                    "timestamp_ms": self._ts_ms(),
                    "ppr": 20,
                    "wheel_mm": 65,
                }
            )
        )
        self._emit_params()

    def _emit_params(self) -> None:
        payload = {
            "type": "params",
            "version": 1,
            "timestamp_ms": self._ts_ms(),
            "mode": self.mode,
            "running": self.running,
            **{k: self.params[k] for k in PARAM_SPECS},
            "pulses_per_rev": 20.0,
            "wheel_diameter_mm": 65.0,
        }
        self._emit(json.dumps(payload))

    def _emit_ack(self, cmd: str, ok: bool, detail: str) -> None:
        self._emit(
            json.dumps(
                {
                    "type": "ack",
                    "version": 1,
                    "timestamp_ms": self._ts_ms(),
                    "cmd": cmd,
                    "ok": ok,
                    "detail": detail,
                }
            )
        )

    def _emit_event(self, event: str, step: int, detail: str) -> None:
        self._emit(
            json.dumps(
                {
                    "type": "event",
                    "version": 1,
                    "timestamp_ms": self._ts_ms(),
                    "event": event,
                    "step": step,
                    "detail": detail,
                    "left_enc": self.left_enc,
                    "right_enc": self.right_enc,
                }
            )
        )

    def _track_curvature(self, s_mm: float) -> tuple[float, bool]:
        """Return (curvature_rad_per_mm, is_intersection) along a repeatable 4.2m test circuit."""
        pos = s_mm % 4200.0
        if 800.0 <= pos < 1300.0:
            return 0.0022, False  # Smooth right curve (err > 0)
        if 1600.0 <= pos < 2050.0:
            return -0.0025, False  # Smooth left curve (err < 0)
        if 2350.0 <= pos < 2580.0:
            return 0.0052, False  # Sharp right corner
        if 3000.0 <= pos < 3060.0:
            return 0.0, True  # Cross intersection marker
        if 3400.0 <= pos < 3650.0:
            return -0.0048, False  # Sharp left corner
        return 0.0, False

    def _sample_sensors(self) -> tuple[list[int], int, float]:
        _, is_intersection = self._track_curvature(self.track_s_mm)
        if is_intersection:
            return [1, 1, 1, 1, 1, 1, 1, 1], 8, 0.0
        pos = self.track_s_mm % 4200.0
        # Grid T-junctions (Left + Straight, Right + Straight) -> robot should go STRAIGHT!
        if 1450.0 <= pos < 1472.0 and abs(self.lateral_err_mm) < 18.0:
            return [1, 1, 1, 1, 1, 0, 0, 0], 5, -3.0
        if 2750.0 <= pos < 2772.0 and abs(self.lateral_err_mm) < 18.0:
            return [0, 0, 0, 1, 1, 1, 1, 1], 5, 3.0
        # True 90-degree corners (single side path, followed by white ahead)
        if 2330.0 <= pos < 2352.0 and abs(self.lateral_err_mm) < 18.0:
            return [0, 0, 0, 1, 1, 1, 1, 1], 5, 3.0
        if 2352.0 <= pos < 2380.0:
            return [0, 0, 0, 0, 0, 0, 0, 0], 0, 0.0
        if 3380.0 <= pos < 3402.0 and abs(self.lateral_err_mm) < 18.0:
            return [1, 1, 1, 1, 1, 0, 0, 0], 5, -3.0
        if 3402.0 <= pos < 3430.0:
            return [0, 0, 0, 0, 0, 0, 0, 0], 0, 0.0
        # 18mm black tape width => sensor triggers when |offset - lateral_err_mm| <= 9mm
        line_half_width = 9.0
        s = [1 if abs(off - self.lateral_err_mm) <= line_half_width else 0 for off in SENSOR_OFFSETS_MM]
        cnt = sum(s)
        err = (sum(IR_WEIGHTS[i] for i in range(8) if s[i]) / cnt) if cnt else 0.0
        return s, cnt, round(err, 2)

    def _motor_drive(self, side: str, pct: float, use_min: bool) -> None:
        trim = self.params["left_trim"] if side == "LEFT" else self.params["right_trim"]
        max_pwm = self.params["motor_max_pct"]
        min_pwm = self.params["motor_min_pct"]
        trimmed = pct * trim
        sat = 1 if abs(trimmed) > max_pwm else 0
        if trimmed > max_pwm:
            trimmed = max_pwm
        elif trimmed < -max_pwm:
            trimmed = -max_pwm

        mag = abs(trimmed)
        if mag < 1.0:
            actual = 0.0
            req = 0.0
            direction = "STOP"
        else:
            req = round(trimmed, 1)
            if use_min:
                span = max(0.0, max_pwm - min_pwm)
                mag = min_pwm + span * (mag / 100.0)
            mag = min(mag, max_pwm)
            actual = round(mag if trimmed > 0 else -mag, 1)
            direction = "FORWARD" if trimmed > 0 else "REVERSE"

        if side == "LEFT":
            self.left_req = req
            self.left_pwm = actual
            self.left_dir = direction
            self.sat_l = sat
        else:
            self.right_req = req
            self.right_pwm = actual
            self.right_dir = direction
            self.sat_r = sat

    def _stop_all(self) -> None:
        self._motor_drive("LEFT", 0.0, False)
        self._motor_drive("RIGHT", 0.0, False)

    def handle_command(self, wire_cmd: str) -> None:
        cmd = wire_cmd.strip()
        if not cmd:
            return
        if cmd in ("x", "ESTOP"):
            self.running = 0
            self._motor_test_active = False
            self._stop_all()
            self.robot_state = "STOPPED"
            self._emit_ack("stop", True, "motors_stopped")
            self._emit_event("STOP", 0, "Stop command received")
            self._emit_params()
            return
        if cmd == "g":
            if self.mode == 1:
                step = self._motor_test_step
                self._motor_test_active = True
                self._motor_test_until_s = time.monotonic() + 1.8
                self._motor_test_side = ["T0", "T1", "T2", "T3", "T4"][step]
                self.left_enc_f = self.right_enc_f = 0.0
                self.left_enc = self.right_enc = 0
                self._emit_event("MOTOR_TEST", step, f"{self._motor_test_side}: simulator step started")
                self._motor_test_step = (step + 1) % 5
            else:
                if self.mode == 4:
                    self.mode = 3
                if self.running == 0:
                    self.prev_err = 0.0
                    self.last_err = 0.0
                    self.arming_until_ms = self._ts_ms() + 1000
                    self._emit_event("ARMING", 0, "1s pre-start arming delay")
                self.running = 1
            self._emit_ack("go", True, "ok")
            self._emit_params()
            return
        if cmd == "r":
            self.mode = 4
            self.running = 1
            rev = self.params["reverse_speed"]
            self.manual_left_pct = -rev
            self.manual_right_pct = -rev
            self.robot_state = "REVERSING"
            self._emit_ack("reverse", True, "reversing")
            self._emit_event("REVERSE", 0, "Manual reverse started")
            self._emit_params()
            return
        if cmd == "f":
            self.mode = 4
            self.running = 1
            spd = self.params["base_speed"]
            self.manual_left_pct = spd
            self.manual_right_pct = spd
            self.robot_state = "MANUAL_FORWARD"
            self._emit_ack("forward", True, "manual_forward")
            self._emit_event("MANUAL_FORWARD", 0, "Manual forward started")
            self._emit_params()
            return
        if cmd.startswith(":DRIVE "):
            l_str, r_str = cmd[7:].split(",", 1)
            self.mode = 4
            self.running = 1
            self.manual_left_pct = max(-100.0, min(100.0, float(l_str)))
            self.manual_right_pct = max(-100.0, min(100.0, float(r_str)))
            self._emit_ack("drive", True, "manual_drive")
            self._emit_event("MANUAL_DRIVE", 0, "Manual drive applied")
            self._emit_params()
            return
        if cmd in ("0", "1", "2", "3", "4"):
            self.mode = int(cmd)
            self.running = 0
            self._motor_test_active = False
            self._stop_all()
            names = {0: "SENSOR_TEST", 1: "MOTOR_TEST", 2: "ENCODER_TEST", 3: "IDLE", 4: "IDLE"}
            self.robot_state = names[self.mode]
            self._emit_ack("mode", True, self.robot_state)
            self._emit_event("MODE_CHANGE", self.mode, self.robot_state)
            self._emit_params()
            return
        if cmd == "+":
            self.params["base_speed"] = min(100.0, self.params["base_speed"] + 5.0)
        elif cmd == "-":
            self.params["base_speed"] = max(0.0, self.params["base_speed"] - 5.0)
        elif cmd == "q":
            self.params["kp"] = min(50.0, self.params["kp"] + 0.5)
        elif cmd == "a":
            self.params["kp"] = max(0.0, self.params["kp"] - 0.5)
        elif cmd == "w":
            self.params["kd"] = min(100.0, self.params["kd"] + 1.0)
        elif cmd == "s":
            self.params["kd"] = max(0.0, self.params["kd"] - 1.0)
        elif cmd == "c":
            self.left_enc_f = self.right_enc_f = 0.0
            self.left_enc = self.right_enc = 0
            self._emit_ack("clear_enc", True, "zeroed")
            self._emit_event("ENC_RESET", 0, "Encoder counts cleared")
        elif cmd in ("?", ":PARAMS"):
            self.emit_hello_and_params()
            return
        elif cmd in ("i", "e"):
            self._emit_telemetry()
            return
        elif cmd == ":PING":
            self._emit_ack("ping", True, "pong")
            return
        elif cmd == ":BEEP":
            if self.params["buzzer_mode"] < 0.5:
                self.params["buzzer_mode"] = 3.0
            self.buzzer_test_until_ms = self._ts_ms() + 450
            self._emit_ack("beep", True, "buzzing")
            return
        elif cmd == ":RESET":
            for k, spec in PARAM_SPECS.items():
                self.params[k] = spec.default
            self._emit_ack("reset", True, "defaults_restored")
        elif cmd == ":TELEM 0":
            self.params["telem_enabled"] = 0.0
            self._emit_ack("telem", True, "off")
        elif cmd == ":TELEM 1":
            self.params["telem_enabled"] = 1.0
            self._emit_ack("telem", True, "on")
        elif cmd.startswith(":RATE "):
            rate = max(1, min(25, int(float(cmd.split()[1]))))
            self.params["telem_rate_hz"] = float(rate)
            self._emit_ack("rate", True, "updated")
        elif cmd.startswith(":OBS "):
            arg = cmd[5:].strip().upper()
            if arg == "CLEAR":
                self.sim_obstacle_cm = 115.0
            else:
                self.sim_obstacle_cm = float(arg)
            self._emit_ack("obs", True, f"sim_obs={self.sim_obstacle_cm}")
            return
        elif cmd.startswith(":SET "):
            fw_to_key = {spec.fw_key: spec.key for spec in PARAM_SPECS.values()}
            for part in cmd[5:].split(","):
                k_fw, v_str = part.strip().split("=", 1)
                k = fw_to_key.get(k_fw.strip(), k_fw.strip())
                if k in PARAM_SPECS:
                    spec = PARAM_SPECS[k]
                    val = max(spec.min_val, min(spec.max_val, float(v_str)))
                    if spec.kind == "bool":
                        val = 1.0 if val >= 0.5 else 0.0
                    elif spec.kind == "int":
                        val = float(round(val))
                    self.params[k] = val
            self._emit_ack("set", True, "updated")
        self._emit_params()

    def step(self) -> None:
        now = time.monotonic()
        dt = min(0.05, max(0.002, now - self._last_step_s))
        self._last_step_s = now

        # Sub-step at 5 ms (200 Hz) to match STM32 LOOP_MS
        steps = max(1, int(round(dt / 0.005)))
        sub_dt = dt / steps

        for _ in range(steps):
            self._step_5ms(sub_dt, now)

        if self.params["telem_enabled"] >= 0.5:
            rate = max(1.0, self.params["telem_rate_hz"])
            if (now - self._last_telem_s) >= (1.0 / rate):
                self._last_telem_s = now
                self._emit_telemetry()

    def _step_5ms(self, dt_s: float, now_s: float) -> None:
        s, cnt, err = self._sample_sensors()
        self.sensors = s
        self.sensor_count = cnt

        if self.mode == 0:
            self._stop_all()
            self.robot_state = "SENSOR_TEST"
            self.error = err
            self.p_term = self.d_term = self.correction = 0.0
            return
        if self.mode == 2:
            self._stop_all()
            self.robot_state = "ENCODER_TEST"
            self.error = err
            self.p_term = self.d_term = self.correction = 0.0
            return
        if self.mode == 1:
            self.robot_state = "MOTOR_TEST"
            if self._motor_test_active:
                if now_s >= self._motor_test_until_s:
                    self._motor_test_active = False
                    self._stop_all()
                    self._emit_event("MOTOR_TEST_DONE", self._motor_test_step, f"Completed {self._motor_test_side}")
                else:
                    if self._motor_test_side == "T0":
                        self._motor_drive("LEFT", 80.0, False)
                        self._motor_drive("RIGHT", 0.0, False)
                    elif self._motor_test_side == "T1":
                        self._motor_drive("LEFT", 0.0, False)
                        self._motor_drive("RIGHT", 80.0, False)
                    elif self._motor_test_side in ("T2", "T4"):
                        self._motor_drive("LEFT", 80.0, False)
                        self._motor_drive("RIGHT", 80.0, False)
                    elif self._motor_test_side == "T3":
                        self._motor_drive("LEFT", -80.0, False)
                        self._motor_drive("RIGHT", -80.0, False)
            else:
                self._stop_all()
            self._advance_encoders(dt_s)
            return

        if self.mode == 4:
            self.error = err
            self.p_term = self.d_term = self.correction = 0.0
            if not self.running:
                self._stop_all()
                self.robot_state = "STOPPED" if self.robot_state == "STOPPED" else "IDLE"
                return
            self._motor_drive("LEFT", self.manual_left_pct, True)
            self._motor_drive("RIGHT", self.manual_right_pct, True)
            if self.manual_left_pct < -1.0 and self.manual_right_pct < -1.0:
                self.robot_state = "REVERSING"
            elif self.manual_left_pct > 1.0 and self.manual_right_pct > 1.0:
                self.robot_state = "MANUAL_FORWARD"
            elif self.manual_left_pct < self.manual_right_pct:
                self.robot_state = "TURNING_LEFT"
            elif self.manual_left_pct > self.manual_right_pct:
                self.robot_state = "TURNING_RIGHT"
            else:
                self.robot_state = "IDLE"
            self._advance_physical_plant(dt_s)
            self._advance_encoders(dt_s)
            return

        # MODE_RUN (3)
        ts_ms = self._ts_ms()
        if self.sim_obstacle_cm is not None and self.params["obstacle_enabled"] >= 0.5 and self.sim_obstacle_cm <= self.params["obstacle_stop_cm"]:
            self.obstacle_detected = 1
        else:
            self.obstacle_detected = 0

        obs_alert = bool(self.params["obstacle_enabled"] >= 0.5 and self.obstacle_detected)
        test_alert = ts_ms < self.buzzer_test_until_ms
        if self.params["buzzer_mode"] >= 0.5 and (obs_alert or test_alert):
            self.buzzer_active = 1 if (ts_ms % 480) < 300 else 0
        else:
            self.buzzer_active = 0

        if not self.running:
            self.turn90_dir = 0
            self.junc_dir = 0
            self.junc_ignore_until_ms = 0
            self._stop_all()
            if self.robot_state not in ("STOPPED", "STOPPED_ALL_BLACK", "OBSTACLE_DETECTED"):
                self.robot_state = "IDLE"
            self.error = err
            self.delta_error = 0.0
            self.p_term = self.d_term = self.correction = 0.0
            self.eff_base_speed = self.params["base_speed"]
            return

        if self.obstacle_detected:
            self._stop_all()
            self.robot_state = "OBSTACLE_DETECTED"
            self.p_term = self.d_term = self.correction = 0.0
            if self.params["obstacle_auto_resume"] < 0.5:
                self.running = 0
                self._emit_params()
            return

        if ts_ms < self.arming_until_ms:
            self._stop_all()
            self.robot_state = "ARMING"
            self.error = err
            return

        if self.turn90_dir != 0:
            elapsed = ts_ms - self.turn90_start_ms
            centered = bool((s[3] or s[4]) and s[0] == 0 and s[1] == 0 and s[6] == 0 and s[7] == 0)
            if (elapsed >= 180 and centered) or elapsed >= int(self.params["turn_90_timeout_ms"]):
                self.last_err = -7.0 if self.turn90_dir < 0 else 7.0
                self.prev_err = err if centered else 0.0
                self.turn90_dir = 0
                self.junc_ignore_until_ms = ts_ms + 550
            else:
                piv = self.params["sharp_turn_speed"] if self.params["sharp_turn_speed"] > 0.0 else 55.0
                self.error = err
                self.p_term = self.d_term = self.correction = 0.0
                self.eff_base_speed = piv
                if self.turn90_dir < 0:
                    self.robot_state = "SHARP_TURN_90_L"
                    self._motor_drive("LEFT", -piv, True)
                    self._motor_drive("RIGHT", piv, True)
                else:
                    self.robot_state = "SHARP_TURN_90_R"
                    self._motor_drive("LEFT", piv, True)
                    self._motor_drive("RIGHT", -piv, True)
                self._advance_physical_plant(dt_s)
                self._advance_encoders(dt_s)
                return

        if self.junc_dir != 0:
            elapsed = ts_ms - self.junc_start_ms
            probe_ms = int(self.params["junction_probe_ms"])
            min_cross = max(40, probe_ms // 2)
            straight_clear = bool(s[0] == 0 and s[7] == 0 and (s[2] or s[3] or s[4] or s[5]))
            timed_out = elapsed >= probe_ms
            if elapsed >= min_cross and straight_clear:
                self.junc_dir = 0
                self.junc_ignore_until_ms = ts_ms + 100
                self.prev_err = err
                self.last_err = err
                self._emit_event("GRID_STRAIGHT", 1, "Straight + side junction: going straight")
            elif (cnt == 0 or timed_out) and self.junc_dir in (-1, 1):
                self.turn90_dir = self.junc_dir
                self.junc_dir = 0
                self.turn90_start_ms = ts_ms
                self.last_err = -7.0 if self.turn90_dir < 0 else 7.0
                self._emit_event("SHARP_90_TURN", self.turn90_dir, "Single 90-deg path detected")
                piv = self.params["sharp_turn_speed"] if self.params["sharp_turn_speed"] > 0.0 else 55.0
                self.robot_state = "SHARP_TURN_90_L" if self.turn90_dir < 0 else "SHARP_TURN_90_R"
                self._motor_drive("LEFT", -piv if self.turn90_dir < 0 else piv, True)
                self._motor_drive("RIGHT", piv if self.turn90_dir < 0 else -piv, True)
                self._advance_physical_plant(dt_s)
                self._advance_encoders(dt_s)
                return
            elif timed_out:
                self.junc_dir = 0
                self.junc_ignore_until_ms = ts_ms + 80
            else:
                probe_spd = min(self.params["base_speed"], 55.0)
                self.robot_state = "JUNCTION_PROBE"
                self.error = err
                self.p_term = self.d_term = self.correction = 0.0
                self.eff_base_speed = probe_spd
                self._motor_drive("LEFT", probe_spd, True)
                self._motor_drive("RIGHT", probe_spd, True)
                self._advance_physical_plant(dt_s)
                self._advance_encoders(dt_s)
                return

        if self.params["turn_90_enabled"] >= 0.5 and 4 <= cnt < 8 and ts_ms >= self.junc_ignore_until_ms:
            left_bar = bool(s[0] == 1 and s[1] == 1 and s[2] == 1 and s[3] == 1 and s[7] == 0)
            right_bar = bool(s[7] == 1 and s[6] == 1 and s[5] == 1 and s[4] == 1 and s[0] == 0)
            if left_bar ^ right_bar:
                self.junc_dir = -1 if left_bar else 1
                self.junc_start_ms = ts_ms
                probe_spd = min(self.params["base_speed"], 55.0)
                self.robot_state = "JUNCTION_PROBE"
                self.error = err
                self.eff_base_speed = probe_spd
                self._motor_drive("LEFT", probe_spd, True)
                self._motor_drive("RIGHT", probe_spd, True)
                self._advance_physical_plant(dt_s)
                self._advance_encoders(dt_s)
                return

        if cnt == 0:
            self.robot_state = "LINE_LOST"
            self.error = self.last_err
            self.previous_error = self.prev_err
            self.delta_error = 0.0
            self.p_term = self.d_term = self.correction = 0.0
            spd = self.params["search_speed"]
            self.eff_base_speed = spd
            if self.last_err < 0.0:
                self._motor_drive("LEFT", -spd, True)
                self._motor_drive("RIGHT", spd, True)
            else:
                self._motor_drive("LEFT", spd, True)
                self._motor_drive("RIGHT", -spd, True)
        elif self.params["stop_on_all_black"] >= 0.5 and cnt == 8:
            self.running = 0
            self._stop_all()
            self.robot_state = "STOPPED_ALL_BLACK"
            self.error = err
            self._emit_event("ALL_BLACK_STOP", 8, "Stopped on all-black line")
            self._emit_params()
            return
        else:
            kp = self.params["kp"]
            kd = self.params["kd"]
            delta_err = err - self.prev_err
            p_term = kp * err
            d_term = kd * delta_err
            corr = p_term + d_term
            eff_base = self.params["base_speed"]
            if self.params["sharp_turn_speed"] > 0.0 and abs(err) >= self.params["sharp_turn_threshold"]:
                eff_base = self.params["sharp_turn_speed"]

            self.previous_error = self.prev_err
            self.error = err
            self.delta_error = round(delta_err, 2)
            self.p_term = round(p_term, 2)
            self.d_term = round(d_term, 2)
            self.correction = round(corr, 2)
            self.eff_base_speed = eff_base

            self.last_err = err
            self.prev_err = err

            if cnt == 8:
                self.robot_state = "INTERSECTION"
            elif abs(err) >= self.params["sharp_turn_threshold"]:
                self.robot_state = "SHARP_TURN"
            elif err < -1.0:
                self.robot_state = "TURNING_LEFT"
            elif err > 1.0:
                self.robot_state = "TURNING_RIGHT"
            else:
                self.robot_state = "LINE_FOLLOWING"

            self._motor_drive("LEFT", eff_base + corr, True)
            self._motor_drive("RIGHT", eff_base - corr, True)

        self._advance_physical_plant(dt_s)
        self._advance_encoders(dt_s)

    def _wheel_speed_mm_s(self, pwm_pct: float, scale: float) -> float:
        if abs(pwm_pct) < 1.0:
            return 0.0
        # Realistic DC motor + L298N response (~420 mm/s at 100% PWM, slight 3% R/L variance)
        sign = 1.0 if pwm_pct > 0 else -1.0
        eff = max(0.0, (abs(pwm_pct) - 22.0) / 78.0)
        return sign * eff * 440.0 * scale

    def _advance_physical_plant(self, dt_s: float) -> None:
        v_l = self._wheel_speed_mm_s(self.left_pwm, 1.00)
        v_r = self._wheel_speed_mm_s(self.right_pwm, 0.97)  # Realistic 3% right motor asymmetry
        v_center = 0.5 * (v_l + v_r)
        omega = (v_l - v_r) / 130.0  # rad/s (+ => turning right)

        curvature, _ = self._track_curvature(self.track_s_mm)
        track_omega = v_center * curvature

        self.track_s_mm = max(0.0, self.track_s_mm + v_center * dt_s)
        self.heading_err_rad += (omega - track_omega) * dt_s
        self.heading_err_rad = max(-1.2, min(1.2, self.heading_err_rad))

        # Sensor bar sits ~55mm ahead of wheel axle; positive heading_err turns robot right -> line shifts left
        self.lateral_err_mm -= v_center * math.sin(self.heading_err_rad) * dt_s
        self.lateral_err_mm -= omega * 55.0 * dt_s
        self.lateral_err_mm = max(-65.0, min(65.0, self.lateral_err_mm))

    def _advance_encoders(self, dt_s: float) -> None:
        v_l = abs(self._wheel_speed_mm_s(self.left_pwm, 1.00))
        v_r = abs(self._wheel_speed_mm_s(self.right_pwm, 0.97))
        mm_per_pulse = math.pi * 65.0 / 20.0
        self.left_enc_f += (v_l * dt_s) / mm_per_pulse
        self.right_enc_f += (v_r * dt_s) / mm_per_pulse
        self.left_enc = int(self.left_enc_f)
        self.right_enc = int(self.right_enc_f)

    def _emit_telemetry(self) -> None:
        self.seq += 1
        mode_map = {0: "SENSOR_TEST", 1: "MOTOR_TEST", 2: "ENCODER_TEST", 3: "LINE_FOLLOW", 4: "MANUAL"}
        payload = {
            "type": "telemetry",
            "version": 1,
            "sequence": self.seq,
            "timestamp_ms": self._ts_ms(),
            "mode": mode_map.get(self.mode, "LINE_FOLLOW"),
            "running": self.running,
            "arming": 1 if (self.running and self._ts_ms() < self.arming_until_ms) else 0,
            "sensors": self.sensors,
            "sensor_count": self.sensor_count,
            "error": round(self.error, 2),
            "previous_error": round(getattr(self, "previous_error", self.prev_err), 2),
            "delta_error": round(self.delta_error, 2),
            "kp": round(self.params["kp"], 2),
            "kd": round(self.params["kd"], 2),
            "p_term": round(self.p_term, 2),
            "d_term": round(self.d_term, 2),
            "correction": round(self.correction, 2),
            "base_speed": round(self.eff_base_speed, 1),
            "left_req": self.left_req,
            "right_req": self.right_req,
            "left_pwm": self.left_pwm,
            "right_pwm": self.right_pwm,
            "left_dir": self.left_dir,
            "right_dir": self.right_dir,
            "left_enc": self.left_enc,
            "right_enc": self.right_enc,
            "sat_l": self.sat_l,
            "sat_r": self.sat_r,
            "obstacle_cm": round(self.sim_obstacle_cm, 1) if self.sim_obstacle_cm is not None else None,
            "obstacle_detected": self.obstacle_detected,
            "ultra_ok": 1 if self.sim_obstacle_cm is not None else 0,
            "buzzer_active": self.buzzer_active,
            "robot_state": self.robot_state,
        }
        self._emit(json.dumps(payload))
