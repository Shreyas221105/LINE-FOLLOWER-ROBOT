"""Tests for command validation, parameter bounds, pending/confirm lifecycle, and simulator."""

from __future__ import annotations

import pytest
from pydantic import ValidationError

from backend.metrics import RobotStateTracker
from backend.models import ParamsUpdateRequest, build_wire_command, format_params_set_wire
from backend.parser import parse_line
from backend.simulator import RobotSimulator


def test_valid_and_invalid_commands():
    for cmd in ("g", "r", "f", "x", "0", "1", "2", "3", "+", "-", "q", "a", "w", "s", "c", "e", "i", "?"):
        wire, norm = build_wire_command(cmd)
        assert wire == cmd.encode("ascii")
        assert norm == cmd

    wire, norm = build_wire_command("ESTOP")
    assert wire == b"\x18x"
    assert norm == "x"

    wire, norm = build_wire_command(":DRIVE -55,55")
    assert wire == b":DRIVE -55.0,55.0\n"

    wire, norm = build_wire_command(":BEEP")
    assert wire == b":BEEP\n"
    assert norm == ":BEEP"

    wire, norm = build_wire_command(":SET kp=7.5,base=70")
    assert wire == b":SET kp=7.5,base=70\n"

    for bad in ("", "rm -rf", "z", ":SET kp=999", ":SET unknown=1", ":RATE 100", ":SET kp=nan", ":DRIVE -150,0"):
        with pytest.raises(ValueError):
            build_wire_command(bad)


def test_parameter_validation_enforces_firmware_bounds():
    req = ParamsUpdateRequest(values={"kp": 12.5, "kd": 25.0, "motor_min_pct": 40, "motor_max_pct": 90})
    assert req.values["kp"] == 12.5
    assert format_params_set_wire({"kp": 12.5, "stop_on_all_black": 1.0}) == ":SET kp=12.50,all_black=1"

    with pytest.raises(ValidationError):
        ParamsUpdateRequest(values={"kp": -1.0})

    with pytest.raises(ValidationError):
        ParamsUpdateRequest(values={"kp": 55.0})

    with pytest.raises(ValidationError):
        ParamsUpdateRequest(values={"motor_min_pct": 90.0, "motor_max_pct": 85.0})

    with pytest.raises(ValidationError):
        ParamsUpdateRequest(values={"telem_rate_hz": 0})


def test_pending_parameter_confirmation_and_timeout():
    tracker = RobotStateTracker()
    tracker.mark_params_pending({"kp": 9.5})
    assert tracker.confirmed_params["kp"] is None
    assert tracker.pending_params["kp"]["status"] == "pending"

    # Simulate timeout before STM32 replies
    tracker.pending_params["kp"]["sent_at_ms"] -= 3000
    tracker.check_pending_timeouts(timeout_ms=1500)
    assert tracker.pending_params["kp"]["status"] == "timeout"
    assert tracker.confirmed_params["kp"] is None

    # Now firmware confirms kp=9.50
    params_msg = parse_line(
        '{"type":"params","version":1,"timestamp_ms":500,"mode":3,"running":0,'
        '"base_speed":65.0,"kp":9.50,"kd":15.00,"search_speed":40.0,"motor_min_pct":45.0,"motor_max_pct":100.0,'
        '"stop_on_all_black":0,"left_trim":1.00,"right_trim":1.00,"sharp_turn_threshold":5.00,"sharp_turn_speed":0.0,'
        '"telem_enabled":1,"telem_rate_hz":15,"comms_timeout_ms":0,"pulses_per_rev":20,"wheel_diameter_mm":65}'
    )
    assert params_msg is not None
    tracker.ingest_message(params_msg)
    assert tracker.confirmed_params["kp"] == 9.5
    assert "kp" not in tracker.pending_params


def test_simulator_responds_with_valid_protocol_and_stays_idle_by_default():
    lines: list[str] = []
    sim = RobotSimulator(lines.append)
    sim.emit_hello_and_params()
    assert sim.running == 0
    sim.handle_command(":SET kp=8.5,base=72")
    assert sim.params["kp"] == 8.5
    assert sim.params["base_speed"] == 72.0
    sim.handle_command("g")
    assert sim.running == 1
    sim.handle_command("r")
    assert sim.running == 1
    assert sim.robot_state == "REVERSING"
    sim.step()
    assert sim.left_pwm < 0.0 and sim.right_pwm < 0.0
    assert sim.left_dir == "REVERSE" and sim.right_dir == "REVERSE"
    sim.handle_command("x")
    assert sim.running == 0
    assert sim.left_pwm == 0.0 and sim.right_pwm == 0.0


def test_simulator_grid_straight_priority_vs_single_90_corner():
    lines: list[str] = []
    sim = RobotSimulator(lines.append)
    sim.params["turn_90_enabled"] = 1.0
    sim.params["sharp_turn_speed"] = 55.0
    sim.params["junction_probe_ms"] = 130.0
    sim.running = 1
    sim.arming_until_ms = 0

    # 1) Grid T-junction (Left + Straight at 1450..1472 mm): must probe straight, then stay STRAIGHT!
    sim.track_s_mm = 1455.0
    sim.lateral_err_mm = 0.0
    sim._step_5ms(0.005, 1.0)
    assert sim.robot_state == "JUNCTION_PROBE"
    assert sim.left_pwm > 0.0 and sim.right_pwm > 0.0  # going straight during probe

    # Move past T-junction bar (>65 ms elapsed) where straight path remains -> goes STRAIGHT, no 90 pivot
    sim.track_s_mm = 1490.0
    sim.lateral_err_mm = 0.0
    sim.junc_start_ms = sim._ts_ms() - 80
    sim._step_5ms(0.005, 1.1)
    assert sim.turn90_dir == 0
    assert sim.junc_dir == 0
    assert sim.robot_state == "LINE_FOLLOWING"

    # 2) True single-path 90-deg Left corner (3380..3402 mm bar -> 3402..3430 mm white ahead): MUST pivot 90 left!
    sim.junc_ignore_until_ms = 0
    sim.track_s_mm = 3385.0
    sim.lateral_err_mm = 0.0
    sim._step_5ms(0.005, 1.2)
    assert sim.robot_state == "JUNCTION_PROBE"

    # Clear tape bar -> white ahead (no straight path) -> triggers SHARP_TURN_90_L
    sim.track_s_mm = 3410.0
    sim._step_5ms(0.005, 1.28)
    assert sim.robot_state == "SHARP_TURN_90_L"
    assert sim.left_pwm < 0.0 and sim.right_pwm > 0.0

    # Simulate holding pivot until minimum hold (180 ms) elapses and center sensors align
    sim.track_s_mm = 100.0
    sim.lateral_err_mm = 0.0
    sim.turn90_start_ms = sim._ts_ms() - 220
    sim._step_5ms(0.005, 1.4)
    assert sim.turn90_dir == 0
    assert sim.robot_state == "LINE_FOLLOWING"


def test_simulator_ultrasonic_obstacle_detection_and_reverse_escape():
    lines: list[str] = []
    sim = RobotSimulator(lines.append)
    sim.running = 1
    sim.arming_until_ms = 0
    sim.params["obstacle_enabled"] = 1.0
    sim.params["obstacle_stop_cm"] = 18.0
    sim.params["obstacle_auto_resume"] = 1.0

    # Place obstacle at 12.0 cm -> stops forward motion
    sim.handle_command(":OBS 12")
    sim._step_5ms(0.005, 1.0)
    assert sim.obstacle_detected == 1
    assert sim.robot_state == "OBSTACLE_DETECTED"
    assert sim.left_pwm == 0.0 and sim.right_pwm == 0.0

    # Reverse command must still work to back away from front obstacle
    sim.handle_command("r")
    sim._step_5ms(0.005, 1.05)
    assert sim.robot_state == "REVERSING"
    assert sim.left_pwm < 0.0 and sim.right_pwm < 0.0

    # Clear obstacle -> auto resumes line follow
    sim.handle_command("3")
    sim.handle_command("g")
    sim.arming_until_ms = 0
    sim.handle_command(":OBS CLEAR")
    sim._step_5ms(0.005, 1.1)
    assert sim.obstacle_detected == 0
    assert sim.robot_state == "LINE_FOLLOWING"

    # Buzzer alert turns ON during obstacle or :BEEP test, and silences when muted (mode=0)
    sim.params["buzzer_mode"] = 3.0
    sim._ts_ms = lambda: 100  # Inside active 0..300ms phase of 480ms beep cycle
    sim.handle_command(":OBS 10")
    sim._step_5ms(0.005, 1.2)
    assert sim.obstacle_detected == 1
    assert sim.buzzer_active == 1

    sim.handle_command(":SET buz_mode=0")
    sim._step_5ms(0.005, 1.25)
    assert sim.buzzer_active == 0

    sim.handle_command(":OBS CLEAR")
    sim.handle_command(":BEEP")
    sim._step_5ms(0.005, 1.3)
    assert sim.params["buzzer_mode"] == 3.0
    assert sim.buzzer_active == 1
    # Every emitted line parses cleanly without malformed frames
    for raw in lines:
        parsed = parse_line(raw)
        assert parsed is not None and parsed.kind != "malformed"
