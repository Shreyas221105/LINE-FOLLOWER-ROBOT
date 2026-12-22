"""Tests for v1 NDJSON telemetry parsing, legacy text parsing, and malformed frames."""

from __future__ import annotations

from backend.metrics import RobotStateTracker
from backend.parser import parse_line


def test_parse_valid_v1_telemetry_preserves_zero_vs_missing():
    line = (
        '{"type":"telemetry","version":1,"sequence":42,"timestamp_ms":12500,'
        '"mode":"LINE_FOLLOW","running":1,"arming":0,'
        '"sensors":[0,0,0,1,1,0,0,0],"sensor_count":2,'
        '"error":0.00,"previous_error":0.00,"delta_error":0.00,'
        '"kp":6.00,"kd":15.00,"p_term":0.00,"d_term":0.00,"correction":0.00,'
        '"base_speed":65.0,"left_req":65.0,"right_req":65.0,"left_pwm":80.8,"right_pwm":80.8,'
        '"left_dir":"FORWARD","right_dir":"FORWARD","left_enc":0,"right_enc":0,'
        '"sat_l":0,"sat_r":0,"robot_state":"LINE_FOLLOWING"}'
    )
    msg = parse_line(line)
    assert msg is not None
    assert msg.kind == "telemetry"
    assert msg.protocol == "v1_json"
    assert msg.data["error"] == 0.0
    assert msg.data["left_enc"] == 0
    assert msg.data["sensors"] == [0, 0, 0, 1, 1, 0, 0, 0]


def test_parse_partial_telemetry_keeps_missing_fields_none():
    line = '{"type":"telemetry","version":1,"sensors":[1,1,0,0,0,0,0,0],"error":-6.0}'
    msg = parse_line(line)
    assert msg is not None
    assert msg.kind == "telemetry"
    assert msg.data["error"] == -6.0
    assert msg.data["kp"] is None
    assert msg.data["left_enc"] is None
    assert msg.data["left_pwm"] is None


def test_parse_malformed_json_and_invalid_sensors():
    bad_json = parse_line('{"type":"telemetry","sensors":[1,0')
    assert bad_json is not None
    assert bad_json.kind == "malformed"

    bad_sensors = parse_line('{"type":"telemetry","sensors":[1,0,2,0,0,0,0,0]}')
    assert bad_sensors is not None
    assert bad_sensors.kind == "malformed"

    non_finite = parse_line('{"type":"telemetry","sensors":[1,1,0,0,0,0,0,0],"error":NaN}')
    assert non_finite is not None
    assert non_finite.kind == "telemetry"
    assert non_finite.data["error"] is None


def test_parse_legacy_stm32_lines():
    p = parse_line("mode=3 run=1 Base=65 Kp(x10)=60 Kd(x10)=150 Min=45")
    assert p is not None and p.kind == "params" and p.protocol == "legacy_text"
    assert p.data["kp"] == 6.0
    assert p.data["kd"] == 15.0
    assert p.data["base_speed"] == 65.0

    ir = parse_line("IR 1 1 0 0 0 0 0 0 | n=2 err(x10)=-60")
    assert ir is not None and ir.kind == "telemetry" and ir.protocol == "legacy_text"
    assert ir.data["sensors"] == [1, 1, 0, 0, 0, 0, 0, 0]
    assert ir.data["error"] == -6.0

    enc = parse_line("ENC L=120 R=118 | dist L=1225 mm R=1204 mm")
    assert enc is not None and enc.kind == "telemetry"
    assert enc.data["left_enc"] == 120
    assert enc.data["right_enc"] == 118


def test_tracker_derives_rpm_without_fabricating_when_missing():
    tracker = RobotStateTracker()
    assert tracker.derived["left_rpm"] is None

    def make_msg(ts: int, l_enc: int, r_enc: int):
        return parse_line(
            f'{{"type":"telemetry","version":1,"sequence":{ts},"timestamp_ms":{ts},'
            f'"mode":"LINE_FOLLOW","running":1,"arming":0,"sensors":[0,0,0,1,1,0,0,0],"sensor_count":2,'
            f'"error":0.0,"previous_error":0.0,"delta_error":0.0,"kp":6.0,"kd":15.0,"p_term":0.0,"d_term":0.0,'
            f'"correction":0.0,"base_speed":65.0,"left_req":65.0,"right_req":65.0,"left_pwm":80.0,"right_pwm":80.0,'
            f'"left_dir":"FORWARD","right_dir":"FORWARD","left_enc":{l_enc},"right_enc":{r_enc},'
            f'"sat_l":0,"sat_r":0,"robot_state":"LINE_FOLLOWING"}}'
        )

    # First sample: insufficient window for RPM
    tracker.ingest_message(make_msg(1000, 100, 100))
    assert tracker.derived["left_rpm"] is None

    # 300ms later: +20 ticks = 1 revolution in 0.3s = 200 RPM
    tracker.ingest_message(make_msg(1300, 120, 120))
    assert tracker.derived["left_rpm"] == 200.0
    assert tracker.derived["right_rpm"] == 200.0
    assert tracker.derived["wheel_sync_status"] == "SYNCHRONIZED"


def test_path_odometry_and_obstacle_marking_and_csv():
    tracker = RobotStateTracker()

    def make_pkt(
        seq: int,
        l_enc: int,
        r_enc: int,
        obs_cm: float | None = 80.0,
        obs_det: int = 0,
        ultra_ok: int = 1,
        state: str = "LINE_FOLLOWING",
    ):
        cm_json = "null" if obs_cm is None else f"{obs_cm:.1f}"
        return parse_line(
            f'{{"type":"telemetry","version":1,"sequence":{seq},"timestamp_ms":{seq * 100},'
            f'"mode":"LINE_FOLLOW","running":1,"arming":0,"sensors":[0,0,0,1,1,0,0,0],"sensor_count":2,'
            f'"error":0.0,"previous_error":0.0,"delta_error":0.0,"kp":6.0,"kd":15.0,"p_term":0.0,"d_term":0.0,'
            f'"correction":0.0,"base_speed":65.0,"left_req":65.0,"right_req":65.0,"left_pwm":80.0,"right_pwm":80.0,'
            f'"left_dir":"FORWARD","right_dir":"FORWARD","left_enc":{l_enc},"right_enc":{r_enc},'
            f'"sat_l":0,"sat_r":0,"obstacle_cm":{cm_json},"obstacle_detected":{obs_det},"ultra_ok":{ultra_ok},'
            f'"robot_state":"{state}"}}'
        )

    # First frame establishes origin (0, 0) heading 0 deg
    tracker.ingest_message(make_pkt(1, 0, 0, 80.0, 0))
    assert tracker.derived["x_mm_est"] == 0.0
    assert tracker.derived["y_mm_est"] == 0.0
    assert len(tracker.path_points) == 1
    assert tracker.path_points[0]["event_mark"] == "START"

    # Drive straight ahead +10 ticks (+Y axis at heading 0 deg)
    tracker.ingest_message(make_pkt(2, 10, 10, 45.0, 0))
    assert tracker.derived["x_mm_est"] == 0.0
    assert tracker.derived["y_mm_est"] > 100.0
    assert tracker.derived["total_distance_mm"] == tracker.derived["y_mm_est"]
    assert len(tracker.obstacle_markers) == 0

    # Detect obstacle at 14.0 cm ahead -> marks obstacle both on path and obstacle list
    tracker.ingest_message(make_pkt(3, 12, 12, 14.0, 1, state="OBSTACLE_DETECTED"))
    assert len(tracker.obstacle_markers) == 1
    obs = tracker.obstacle_markers[0]
    assert obs["obstacle_cm"] == 14.0
    # Robot moved +Y; obstacle is 80mm offset + 140mm = 220mm further +Y ahead
    assert obs["obstacle_x_mm"] == tracker.derived["x_mm_est"]
    assert round(obs["obstacle_y_mm"] - obs["robot_y_mm"], 1) == 220.0
    assert tracker.path_points[-1]["event_mark"] == "OBSTACLE_DETECTED"

    # Path CSV contains header, path coordinates, and obstacle mark metadata
    csv_text = tracker.export_path_csv()
    assert "point_id,wall_ms,wall_time_iso,robot_ts_ms,sequence,event_mark,mark_label,robot_x_mm,robot_y_mm" in csv_text
    assert "OBSTACLE_DETECTED" in csv_text
    assert "14.0" in csv_text

    # Clear resets origin back to (0, 0)
    tracker.clear_path()
    assert len(tracker.path_points) == 0
    assert len(tracker.obstacle_markers) == 0
    assert tracker.derived["x_mm_est"] == 0.0
    assert tracker.derived["y_mm_est"] == 0.0
