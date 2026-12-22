"""Pydantic models for API commands, parameter validation, and telemetry state."""

from __future__ import annotations

import math
from typing import Any, Literal

from pydantic import BaseModel, Field, field_validator

from .config import PARAM_SPECS


class CommandRequest(BaseModel):
    """Single-character or structured firmware command."""

    command: str = Field(..., min_length=1, max_length=64)

    @field_validator("command")
    @classmethod
    def validate_cmd(cls, v: str) -> str:
        cleaned = v.strip()
        if not cleaned:
            raise ValueError("Command cannot be empty")
        return cleaned


class ParamsUpdateRequest(BaseModel):
    """Validated firmware parameter update request."""

    values: dict[str, float | int | bool]

    @field_validator("values")
    @classmethod
    def validate_values(cls, vals: dict[str, float | int | bool]) -> dict[str, float]:
        if not vals:
            raise ValueError("No parameters supplied")
        validated: dict[str, float] = {}
        for k, raw in vals.items():
            if k not in PARAM_SPECS:
                raise ValueError(f"Unknown parameter: {k}")
            spec = PARAM_SPECS[k]
            if isinstance(raw, bool):
                num = 1.0 if raw else 0.0
            else:
                try:
                    num = float(raw)
                except (TypeError, ValueError) as exc:
                    raise ValueError(f"Invalid numeric value for {k}") from exc
            if not math.isfinite(num):
                raise ValueError(f"Non-finite value for {k}")
            if num < spec.min_val or num > spec.max_val:
                raise ValueError(
                    f"{k}={num} outside firmware bounds [{spec.min_val}, {spec.max_val}]"
                )
            if spec.kind == "bool":
                num = 1.0 if num >= 0.5 else 0.0
            elif spec.kind == "int":
                num = float(round(num))
            validated[k] = num

        # Cross-parameter constraint from MotorDrive(): motor_min_pct < motor_max_pct
        if "motor_min_pct" in validated and "motor_max_pct" in validated:
            if validated["motor_min_pct"] >= validated["motor_max_pct"]:
                raise ValueError("motor_min_pct must be strictly less than motor_max_pct")
        return validated


class ModeSwitchRequest(BaseModel):
    source_mode: Literal["hardware", "simulator"]


class SerialConfigRequest(BaseModel):
    port: str = Field(..., min_length=1, max_length=256)
    baud_rate: int = Field(default=115200, ge=9600, le=921600)


class RecordingRequest(BaseModel):
    enabled: bool


ALLOWED_SINGLE_COMMANDS = {
    "g": "Go / Start",
    "r": "Manual Reverse",
    "f": "Manual Forward",
    "x": "Stop / Emergency Stop",
    "0": "Sensor Test Mode",
    "1": "Motor Test Mode",
    "2": "Encoder Test Mode",
    "3": "Line Following Mode",
    "+": "Base Speed +5%",
    "-": "Base Speed -5%",
    "q": "Kp +0.5",
    "a": "Kp -0.5",
    "w": "Kd +1.0",
    "s": "Kd -1.0",
    "c": "Reset Encoder Counts",
    "e": "Read Encoders",
    "i": "Read IR Sensors",
    "?": "Read Parameters",
}

ALLOWED_LINE_COMMANDS = {
    ":PARAMS",
    ":RESET",
    ":PING",
    ":BEEP",
    ":TELEM 0",
    ":TELEM 1",
}


def build_wire_command(cmd: str) -> tuple[bytes, str]:
    """Validate an incoming user command and return (wire_bytes, normalized_label)."""
    if cmd in ALLOWED_SINGLE_COMMANDS:
        return cmd.encode("ascii"), cmd
    if cmd == "ESTOP":
        return b"\x18x", "x"
    if cmd in ALLOWED_LINE_COMMANDS:
        return (cmd + "\n").encode("ascii"), cmd
    if cmd.startswith(":RATE "):
        try:
            rate = int(float(cmd.split(None, 1)[1]))
        except (IndexError, ValueError) as exc:
            raise ValueError("Invalid :RATE value") from exc
        if rate < 1 or rate > 25:
            raise ValueError("Telemetry rate must be between 1 and 25 Hz")
        norm = f":RATE {rate}"
        return (norm + "\n").encode("ascii"), norm
    if cmd.startswith(":DRIVE "):
        body = cmd[7:].strip()
        parts = [p.strip() for p in body.split(",")]
        if len(parts) != 2:
            raise ValueError(":DRIVE requires left,right percentages")
        try:
            l_val = float(parts[0])
            r_val = float(parts[1])
        except ValueError as exc:
            raise ValueError("Invalid numeric values for :DRIVE") from exc
        if not (math.isfinite(l_val) and math.isfinite(r_val)):
            raise ValueError("Non-finite values for :DRIVE")
        if l_val < -100.0 or l_val > 100.0 or r_val < -100.0 or r_val > 100.0:
            raise ValueError(":DRIVE speeds must be within [-100, 100]%")
        norm = f":DRIVE {l_val:.1f},{r_val:.1f}"
        return (norm + "\n").encode("ascii"), norm
    if cmd.startswith(":OBS "):
        try:
            cm_val = float(cmd.split(None, 1)[1])
        except (IndexError, ValueError) as exc:
            raise ValueError("Invalid :OBS distance") from exc
        if not math.isfinite(cm_val) or cm_val < 0.0 or cm_val > 400.0:
            raise ValueError(":OBS distance must be within [0, 400] cm")
        norm = f":OBS {cm_val:.1f}"
        return (norm + "\n").encode("ascii"), norm
    if cmd == ":OBS CLEAR":
        return b":OBS CLEAR\n", ":OBS CLEAR"
    if cmd.startswith(":SET "):
        body = cmd[5:].strip()
        if not body:
            raise ValueError("Empty :SET payload")
        # Validate every key=val pair before emitting on UART
        parts = [p.strip() for p in body.split(",") if p.strip()]
        if not parts:
            raise ValueError("Empty :SET payload")
        fw_to_spec = {spec.fw_key: spec for spec in PARAM_SPECS.values()}
        fw_to_spec.update({spec.key: spec for spec in PARAM_SPECS.values()})
        clean_parts: list[str] = []
        for part in parts:
            if "=" not in part:
                raise ValueError(f"Malformed :SET assignment: {part}")
            k, v_str = [x.strip() for x in part.split("=", 1)]
            if k not in fw_to_spec:
                raise ValueError(f"Unknown firmware parameter key: {k}")
            spec = fw_to_spec[k]
            val = float(v_str)
            if not math.isfinite(val) or val < spec.min_val or val > spec.max_val:
                raise ValueError(
                    f"{k}={val} outside firmware bounds [{spec.min_val}, {spec.max_val}]"
                )
            clean_parts.append(f"{spec.fw_key}={val:g}")
        norm = ":SET " + ",".join(clean_parts)
        return (norm + "\n").encode("ascii"), norm
    raise ValueError(f"Unsupported or unsafe command: {cmd!r}")


def format_params_set_wire(values: dict[str, float]) -> str:
    """Serialize validated parameter dict into STM32 :SET command string."""
    parts: list[str] = []
    for k, val in values.items():
        spec = PARAM_SPECS[k]
        if spec.kind == "bool":
            parts.append(f"{spec.fw_key}={1 if val >= 0.5 else 0}")
        elif spec.kind == "int":
            parts.append(f"{spec.fw_key}={int(round(val))}")
        else:
            parts.append(f"{spec.fw_key}={val:.2f}")
    return ":SET " + ",".join(parts)
