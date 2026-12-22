"""Robust parser for STM32 v1 NDJSON messages and legacy plain-text output."""

from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass
from typing import Any

LEGACY_PARAMS_RE = re.compile(
    r"^mode=(\d+)\s+run=(\d+)\s+Base=(-?\d+)\s+Kp\(x10\)=(-?\d+)\s+Kd\(x10\)=(-?\d+)\s+Min=(-?\d+)"
)
LEGACY_IR_RE = re.compile(
    r"^IR\s+([01])\s+([01])\s+([01])\s+([01])\s+([01])\s+([01])\s+([01])\s+([01])\s*\|\s*n=(\d+)\s+err\(x10\)=(-?\d+)"
)
LEGACY_ENC_RE = re.compile(
    r"^ENC\s+L=(\d+)\s+R=(\d+)(?:\s*\|\s*dist\s+L=(-?\d+)\s*mm\s+R=(-?\d+)\s*mm)?"
)
LEGACY_RAMP_RE = re.compile(r"^duty=(\d+)%\s+L=(\d+)\s+R=(\d+)")


@dataclass
class ParsedMessage:
    kind: str  # "telemetry" | "params" | "ack" | "event" | "hello" | "legacy_text" | "malformed"
    protocol: str  # "v1_json" | "legacy_text" | "invalid"
    data: dict[str, Any]
    raw: str


def _safe_float(val: Any) -> float | None:
    if val is None or isinstance(val, bool):
        return None
    try:
        f = float(val)
    except (TypeError, ValueError):
        return None
    return f if math.isfinite(f) else None


def _safe_int(val: Any) -> int | None:
    if val is None or isinstance(val, bool):
        return None
    try:
        return int(val)
    except (TypeError, ValueError):
        return None


def _parse_v1_telemetry(obj: dict[str, Any], raw: str) -> ParsedMessage:
    sensors_raw = obj.get("sensors")
    sensors: list[int] | None = None
    if isinstance(sensors_raw, list) and len(sensors_raw) == 8:
        parsed_s: list[int] = []
        valid = True
        for item in sensors_raw:
            if item in (0, 1) and not isinstance(item, bool):
                parsed_s.append(int(item))
            else:
                valid = False
                break
        if valid:
            sensors = parsed_s

    if sensors is None:
        return ParsedMessage("malformed", "invalid", {"reason": "invalid_sensors"}, raw)

    data: dict[str, Any] = {
        "version": _safe_int(obj.get("version")) or 1,
        "sequence": _safe_int(obj.get("sequence")),
        "timestamp_ms": _safe_int(obj.get("timestamp_ms")),
        "mode": str(obj.get("mode")) if obj.get("mode") is not None else None,
        "running": _safe_int(obj.get("running")),
        "arming": _safe_int(obj.get("arming")),
        "sensors": sensors,
        "sensor_count": _safe_int(obj.get("sensor_count")),
        "error": _safe_float(obj.get("error")),
        "previous_error": _safe_float(obj.get("previous_error")),
        "delta_error": _safe_float(obj.get("delta_error")),
        "kp": _safe_float(obj.get("kp")),
        "kd": _safe_float(obj.get("kd")),
        "p_term": _safe_float(obj.get("p_term")),
        "d_term": _safe_float(obj.get("d_term")),
        "correction": _safe_float(obj.get("correction")),
        "base_speed": _safe_float(obj.get("base_speed")),
        "left_req": _safe_float(obj.get("left_req")),
        "right_req": _safe_float(obj.get("right_req")),
        "left_pwm": _safe_float(obj.get("left_pwm")),
        "right_pwm": _safe_float(obj.get("right_pwm")),
        "left_dir": str(obj.get("left_dir")) if obj.get("left_dir") is not None else None,
        "right_dir": str(obj.get("right_dir")) if obj.get("right_dir") is not None else None,
        "left_enc": _safe_int(obj.get("left_enc")),
        "right_enc": _safe_int(obj.get("right_enc")),
        "sat_l": _safe_int(obj.get("sat_l")),
        "sat_r": _safe_int(obj.get("sat_r")),
        "obstacle_cm": _safe_float(obj.get("obstacle_cm")),
        "obstacle_detected": _safe_int(obj.get("obstacle_detected")),
        "ultra_ok": _safe_int(obj.get("ultra_ok")),
        "buzzer_active": _safe_int(obj.get("buzzer_active")),
        "robot_state": str(obj.get("robot_state")) if obj.get("robot_state") is not None else None,
    }
    return ParsedMessage("telemetry", "v1_json", data, raw)


def parse_line(raw_line: str) -> ParsedMessage | None:
    """Parse one newline-delimited serial line from STM32."""
    line = raw_line.strip()
    if not line:
        return None

    # JSON frames (possibly preceded by stray boot noise before '{')
    if line.startswith("{"):
        try:
            obj = json.loads(line)
        except json.JSONDecodeError as exc:
            return ParsedMessage("malformed", "invalid", {"reason": f"json_decode: {exc.msg}"}, line)
        if not isinstance(obj, dict):
            return ParsedMessage("malformed", "invalid", {"reason": "json_not_object"}, line)

        msg_type = obj.get("type")
        if msg_type == "telemetry":
            return _parse_v1_telemetry(obj, line)
        if msg_type == "params":
            return ParsedMessage("params", "v1_json", obj, line)
        if msg_type == "ack":
            return ParsedMessage("ack", "v1_json", obj, line)
        if msg_type == "event":
            return ParsedMessage("event", "v1_json", obj, line)
        if msg_type == "hello":
            return ParsedMessage("hello", "v1_json", obj, line)
        return ParsedMessage("malformed", "invalid", {"reason": f"unknown_type:{msg_type}"}, line)

    # Legacy STM32 plain-text messages (compatible with original unmodified firmware)
    m = LEGACY_PARAMS_RE.match(line)
    if m:
        mode_i, run_i, base_i, kp10, kd10, min_i = (int(g) for g in m.groups())
        mode_map = {0: "SENSOR_TEST", 1: "MOTOR_TEST", 2: "ENCODER_TEST", 3: "LINE_FOLLOW"}
        return ParsedMessage(
            "params",
            "legacy_text",
            {
                "mode": mode_i,
                "mode_name": mode_map.get(mode_i, "UNKNOWN"),
                "running": run_i,
                "base_speed": float(base_i),
                "kp": kp10 / 10.0,
                "kd": kd10 / 10.0,
                "motor_min_pct": float(min_i),
            },
            line,
        )

    m = LEGACY_IR_RE.match(line)
    if m:
        groups = m.groups()
        sensors = [int(groups[i]) for i in range(8)]
        n = int(groups[8])
        err = int(groups[9]) / 10.0
        return ParsedMessage(
            "telemetry",
            "legacy_text",
            {
                "sensors": sensors,
                "sensor_count": n,
                "error": err,
                "robot_state": "LINE_LOST" if n == 0 else "LEGACY_IR",
            },
            line,
        )

    m = LEGACY_ENC_RE.match(line)
    if m:
        l_cnt = int(m.group(1))
        r_cnt = int(m.group(2))
        return ParsedMessage(
            "telemetry",
            "legacy_text",
            {
                "left_enc": l_cnt,
                "right_enc": r_cnt,
            },
            line,
        )

    m = LEGACY_RAMP_RE.match(line)
    if m:
        duty, l_cnt, r_cnt = int(m.group(1)), int(m.group(2)), int(m.group(3))
        return ParsedMessage(
            "event",
            "legacy_text",
            {"event": "MOTOR_RAMP", "step": duty, "detail": line, "left_enc": l_cnt, "right_enc": r_cnt},
            line,
        )

    if line.startswith(("T0:", "T1:", "T2:", "T3:", "T4:", "done step", "Line follower ready")):
        return ParsedMessage("event", "legacy_text", {"event": "LEGACY_LOG", "detail": line}, line)

    return ParsedMessage("malformed", "invalid", {"reason": "unrecognized_line"}, line)
