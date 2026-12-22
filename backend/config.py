"""Configuration and firmware-verified parameter specifications."""

from __future__ import annotations

import os
from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class ParamSpec:
    key: str
    fw_key: str
    label: str
    unit: str
    min_val: float
    max_val: float
    step: float
    default: float
    kind: str  # "float" | "int" | "bool"
    description: str


# Exact compile-time defaults and bounds enforced in Core/Src/main.c
PARAM_SPECS: dict[str, ParamSpec] = {
    "base_speed": ParamSpec(
        key="base_speed",
        fw_key="base",
        label="Base Speed",
        unit="%",
        min_val=0.0,
        max_val=100.0,
        step=1.0,
        default=65.0,
        kind="float",
        description="Nominal forward drive request before PD steering correction (clamped 0..100%).",
    ),
    "kp": ParamSpec(
        key="kp",
        fw_key="kp",
        label="Proportional Gain (Kp)",
        unit="",
        min_val=0.0,
        max_val=50.0,
        step=0.25,
        default=6.0,
        kind="float",
        description="Proportional gain in firmware law: corr = Kp * err + Kd * (err - prevErr).",
    ),
    "kd": ParamSpec(
        key="kd",
        fw_key="kd",
        label="Derivative Gain (Kd)",
        unit="",
        min_val=0.0,
        max_val=100.0,
        step=0.5,
        default=15.0,
        kind="float",
        description="Derivative gain on unscaled delta error (err - prevErr) per 5 ms loop step.",
    ),
    "search_speed": ParamSpec(
        key="search_speed",
        fw_key="search",
        label="Line-Loss Search Speed",
        unit="%",
        min_val=0.0,
        max_val=100.0,
        step=1.0,
        default=55.0,
        kind="float",
        description="Spin speed used when all 8 IR sensors lose the line (n == 0).",
    ),
    "reverse_speed": ParamSpec(
        key="reverse_speed",
        fw_key="rev_spd",
        label="Manual Reverse Speed",
        unit="%",
        min_val=0.0,
        max_val=100.0,
        step=1.0,
        default=85.0,
        kind="float",
        description="Speed % used when commanding manual Reverse ('r' / REVERSE button). High torque default (85% -> ~92% PWM).",
    ),
    "left_invert": ParamSpec(
        key="left_invert",
        fw_key="l_inv",
        label="Invert Left Motor Polarity",
        unit="bool",
        min_val=0.0,
        max_val=1.0,
        step=1.0,
        default=0.0,
        kind="bool",
        description="Set 1 to reverse Left motor H-bridge polarity in firmware if wired backwards.",
    ),
    "right_invert": ParamSpec(
        key="right_invert",
        fw_key="r_inv",
        label="Invert Right Motor Polarity",
        unit="bool",
        min_val=0.0,
        max_val=1.0,
        step=1.0,
        default=0.0,
        kind="bool",
        description="Set 1 to reverse Right motor H-bridge polarity in firmware if wired backwards.",
    ),
    "motor_min_pct": ParamSpec(
        key="motor_min_pct",
        fw_key="min_pwm",
        label="Minimum Motor PWM",
        unit="%",
        min_val=0.0,
        max_val=95.0,
        step=1.0,
        default=58.0,
        kind="float",
        description="Deadzone lift in MotorDrive(useMin=1): maps 1..100% requests onto min..max PWM.",
    ),
    "motor_max_pct": ParamSpec(
        key="motor_max_pct",
        fw_key="max_pwm",
        label="Maximum Motor PWM",
        unit="%",
        min_val=10.0,
        max_val=100.0,
        step=1.0,
        default=100.0,
        kind="float",
        description="Upper motor PWM clamp in MotorDrive(). Must exceed Minimum Motor PWM.",
    ),
    "stop_on_all_black": ParamSpec(
        key="stop_on_all_black",
        fw_key="all_black",
        label="Stop on All-Black",
        unit="bool",
        min_val=0.0,
        max_val=1.0,
        step=1.0,
        default=0.0,
        kind="bool",
        description="When 1, stops robot if all 8 IR sensors detect black simultaneously.",
    ),
    "left_trim": ParamSpec(
        key="left_trim",
        fw_key="l_trim",
        label="Left Motor Trim",
        unit="x",
        min_val=0.50,
        max_val=1.50,
        step=0.01,
        default=1.00,
        kind="float",
        description="Left motor scale factor applied inside MotorDrive().",
    ),
    "right_trim": ParamSpec(
        key="right_trim",
        fw_key="r_trim",
        label="Right Motor Trim",
        unit="x",
        min_val=0.50,
        max_val=1.50,
        step=0.01,
        default=1.00,
        kind="float",
        description="Right motor scale factor applied inside MotorDrive().",
    ),
    "sharp_turn_threshold": ParamSpec(
        key="sharp_turn_threshold",
        fw_key="sharp_thr",
        label="Sharp Turn Threshold",
        unit="|err|",
        min_val=1.0,
        max_val=7.0,
        step=0.5,
        default=5.0,
        kind="float",
        description="Error magnitude threshold (1..7) classifying SHARP_TURN state and optional speed cap.",
    ),
    "sharp_turn_speed": ParamSpec(
        key="sharp_turn_speed",
        fw_key="sharp_spd",
        label="Sharp / 90° Turn Speed",
        unit="%",
        min_val=0.0,
        max_val=100.0,
        step=1.0,
        default=45.0,
        kind="float",
        description="Pivot speed for 90° corners and base speed cap when |err| >= Sharp Turn Threshold.",
    ),
    "turn_90_enabled": ParamSpec(
        key="turn_90_enabled",
        fw_key="turn90",
        label="90° Sharp Corner Pivot",
        unit="bool",
        min_val=0.0,
        max_val=1.0,
        step=1.0,
        default=1.0,
        kind="bool",
        description="Detects 90° L/R corner tape signatures (S1..S3 or S6..S8) and pivots until centered.",
    ),
    "turn_90_timeout_ms": ParamSpec(
        key="turn_90_timeout_ms",
        fw_key="turn90_ms",
        label="90° Pivot Timeout",
        unit="ms",
        min_val=150.0,
        max_val=2000.0,
        step=25.0,
        default=950.0,
        kind="int",
        description="Maximum time (ms) allowed for a 90° corner pivot before falling back to PD/search.",
    ),
    "junction_probe_ms": ParamSpec(
        key="junction_probe_ms",
        fw_key="junc_ms",
        label="Grid Junction Probe",
        unit="ms",
        min_val=40.0,
        max_val=350.0,
        step=10.0,
        default=110.0,
        kind="int",
        description="Forward crossing window to check if a Straight path exists (if Straight + Side -> go straight; if only Side -> 90° turn).",
    ),
    "obstacle_enabled": ParamSpec(
        key="obstacle_enabled",
        fw_key="obs_en",
        label="Ultrasonic Obstacle Stop",
        unit="bool",
        min_val=0.0,
        max_val=1.0,
        step=1.0,
        default=1.0,
        kind="bool",
        description="Stop forward motion when HC-SR04 (TRIG PB0/A3, ECHO PA4/A2) detects object within threshold.",
    ),
    "obstacle_stop_cm": ParamSpec(
        key="obstacle_stop_cm",
        fw_key="obs_cm",
        label="Obstacle Stop Threshold",
        unit="cm",
        min_val=5.0,
        max_val=150.0,
        step=1.0,
        default=18.0,
        kind="float",
        description="Distance threshold in cm below which forward/line-following motion pauses.",
    ),
    "obstacle_auto_resume": ParamSpec(
        key="obstacle_auto_resume",
        fw_key="obs_res",
        label="Obstacle Auto-Resume",
        unit="bool",
        min_val=0.0,
        max_val=1.0,
        step=1.0,
        default=1.0,
        kind="bool",
        description="When 1, resumes line following after obstacle clears; when 0, latches STOP until START.",
    ),
    "buzzer_mode": ParamSpec(
        key="buzzer_mode",
        fw_key="buz_mode",
        label="Obstacle Buzzer Mode (A4)",
        unit="mode",
        min_val=0.0,
        max_val=3.0,
        step=1.0,
        default=3.0,
        kind="int",
        description="3-pin buzzer on PC1/A4: 0=OFF, 1=Active DC (KY-012), 2=Passive 2.4kHz (KY-006), 3=Dual Auto.",
    ),
    "telem_rate_hz": ParamSpec(
        key="telem_rate_hz",
        fw_key="rate",
        label="Telemetry Rate",
        unit="Hz",
        min_val=1.0,
        max_val=25.0,
        step=1.0,
        default=15.0,
        kind="int",
        description="STM32 non-blocking telemetry publish frequency (1..25 Hz).",
    ),
    "telem_enabled": ParamSpec(
        key="telem_enabled",
        fw_key="telem",
        label="Telemetry Stream",
        unit="bool",
        min_val=0.0,
        max_val=1.0,
        step=1.0,
        default=1.0,
        kind="bool",
        description="Enable/disable periodic STM32 NDJSON telemetry without disabling robot control.",
    ),
    "comms_timeout_ms": ParamSpec(
        key="comms_timeout_ms",
        fw_key="wdog",
        label="Comms Watchdog Timeout",
        unit="ms",
        min_val=0.0,
        max_val=10000.0,
        step=250.0,
        default=0.0,
        kind="int",
        description="0 = disabled (safe for standalone button runs). >0 stops motors if no UART RX within timeout.",
    ),
}


HARDWARE_SPEC: dict[str, Any] = {
    "mcu": "STM32G474RETx (NUCLEO-G474RE @ 170 MHz)",
    "ble_bridge": "ESP32-C3 (C3-XZRR) BLE NUS -> /tmp/cu.c3-ble @ 115200 8N1",
    "ir_array": "RLS08 8-channel digital array (BLACK_IS_HIGH = 1)",
    "ir_pins": ["PA10", "PB3", "PB5", "PB4", "PA8", "PA9", "PC7", "PB6"],
    "ir_weights": [-7, -5, -3, -1, 1, 3, 5, 7],
    "left_motor": {"in1": "PA6", "in2": "PA5", "pwm": "PA7 (TIM3_CH2, 10 kHz, ARR=999)"},
    "right_motor": {"in3": "PA0", "in4": "PA1", "pwm": "PB10 (TIM2_CH3, 10 kHz, ARR=999)"},
    "encoders": {"left": "PB9 (EXTI9_5)", "right": "PB8 (EXTI9_5)", "ppr": 20.0, "wheel_mm": 65.0},
    "ultrasonic": {
        "trig": "PB0 (Arduino A3)",
        "echo": "PA4 (Arduino A2 — TT_a 3.3V max: use 1k/2k divider on 5V HC-SR04)",
    },
    "buzzer": {
        "signal": "PC1 (Arduino A4, TIM1_CH2 / GPIO)",
        "gnd": "GND (- orange wire)",
        "power": "3V3 or NC (middle yellow wire)",
    },
    "control_loop": {
        "period_ms": 5,
        "frequency_hz": 200,
        "equation": "correction = Kp * error + Kd * (error - previousError)",
        "derivative_note": "Derivative term uses raw delta error per 5 ms tick (NOT divided by dt).",
        "steering_sign": "left_cmd = base + correction; right_cmd = base - correction (err > 0 => line right => turn right)",
        "obstacle_sensor": True,
    },
}


class Settings:
    def __init__(self) -> None:
        self.ble_sticker_id: str = os.environ.get("C3_STICKER_ID", "XZRR")
        self.serial_port: str = os.environ.get("ROBOT_SERIAL_PORT", "/tmp/cu.c3-ble")
        self.baud_rate: int = int(os.environ.get("ROBOT_BAUD_RATE", "115200"))
        self.host: str = os.environ.get("BACKEND_HOST", "127.0.0.1")
        self.port: int = int(os.environ.get("BACKEND_PORT", "8765"))
        self.stale_ms: int = int(os.environ.get("TELEMETRY_STALE_MS", "1200"))
        self.nominal_wheelbase_mm: float = float(os.environ.get("NOMINAL_WHEELBASE_MM", "130.0"))
        self.param_ack_timeout_ms: int = int(os.environ.get("PARAM_ACK_TIMEOUT_MS", "1800"))


settings = Settings()
