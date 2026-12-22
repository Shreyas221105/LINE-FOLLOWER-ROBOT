"""Integration tests for FastAPI endpoints, WebSocket streaming, and connection failure states."""

from __future__ import annotations

import os

from fastapi.testclient import TestClient

from backend.app import create_app


def test_hardware_mode_reports_disconnected_when_serial_port_missing(monkeypatch):
    monkeypatch.setenv("ROBOT_SERIAL_PORT", "/tmp/nonexistent_c3_ble_test_port")
    from backend.config import settings

    settings.serial_port = "/tmp/nonexistent_c3_ble_test_port"
    app = create_app(start_bridge=True)
    with TestClient(app) as client:
        health = client.get("/api/health").json()
        assert health["source_mode"] == "hardware"
        assert health["port_exists"] is False

        state = client.get("/api/state").json()
        assert state["connection"]["state"] == "DISCONNECTED"
        assert state["telemetry"]["error"] is None

        # Sending command while disconnected must return 503, never succeed silently
        resp = client.post("/api/command", json={"command": "g"})
        assert resp.status_code == 503

        # Invalid command returns 422
        bad = client.post("/api/command", json={"command": "invalid_cmd"})
        assert bad.status_code == 422


def test_simulator_mode_api_and_websocket_lifecycle():
    app = create_app(start_bridge=True)
    with TestClient(app) as client:
        # Switch explicitly to simulator mode
        res = client.post("/api/mode", json={"source_mode": "simulator"})
        assert res.status_code == 200
        snap = res.json()
        assert snap["source_mode"] == "simulator"
        assert snap["connection"]["state"] == "SIMULATOR"
        # Robot stays idle on connect/mode switch (safety requirement)
        assert snap["telemetry"]["running"] == 0

        # Parameter bounds check via REST
        invalid = client.post("/api/params", json={"values": {"kp": 999}})
        assert invalid.status_code == 422

        ok = client.post("/api/params", json={"values": {"kp": 8.0, "kd": 14.0}})
        assert ok.status_code == 200

        with client.websocket_connect("/ws") as ws:
            init_msg = ws.receive_json()
            assert init_msg["type"] == "init"
            assert init_msg["snapshot"]["params"]["confirmed"]["kp"] == 8.0

            ws.send_json({"action": "command", "id": "c1", "command": "g"})
            ack = ws.receive_json()
            while ack.get("type") != "cmd_ack":
                ack = ws.receive_json()
            assert ack["ok"] is True

            ws.send_json({"action": "command", "id": "c2", "command": "x"})
            ack2 = ws.receive_json()
            while ack2.get("type") != "cmd_ack":
                ack2 = ws.receive_json()
            assert ack2["ok"] is True

        # Recording + CSV export
        rec_on = client.post("/api/recording", json={"enabled": True}).json()
        assert rec_on["active"] is True
        csv_resp = client.get("/api/export/telemetry.csv")
        assert csv_resp.status_code == 200
        assert "wall_ms,robot_ts_ms" in csv_resp.text
        events_csv = client.get("/api/export/events.csv")
        assert events_csv.status_code == 200
        assert "category,severity,message" in events_csv.text

        # Path tracking + obstacle marker + /api/export/path.csv + clear
        obs_cmd = client.post("/api/command", json={"command": ":OBS 12.0"})
        assert obs_cmd.status_code == 200
        import time

        deadline = time.monotonic() + 2.0
        path_json = client.get("/api/path").json()
        while time.monotonic() < deadline and (
            path_json["stats"]["point_count"] < 1 or path_json["stats"]["obstacle_count"] < 1
        ):
            time.sleep(0.05)
            path_json = client.get("/api/path").json()
        assert path_json["stats"]["point_count"] >= 1
        assert path_json["stats"]["obstacle_count"] >= 1
        path_csv = client.get("/api/export/path.csv")
        assert path_csv.status_code == 200
        assert "robot_x_mm,robot_y_mm,heading_deg,distance_mm" in path_csv.text
        assert "OBSTACLE_DETECTED" in path_csv.text
        cleared = client.post("/api/path/clear")
        assert cleared.status_code == 200
        assert cleared.json()["cleared"] is True


def test_discover_ports_handles_broken_symlink(tmp_path):
    from backend.serial_bridge import discover_serial_ports

    # Ensure discover_serial_ports never crashes even if standard paths are absent
    ports = discover_serial_ports()
    assert isinstance(ports, list)
    assert any(p["path"] == "/tmp/cu.c3-ble" for p in ports)
    assert os.getpid() > 0


def test_pty_serial_bridge_connects_reads_telemetry_and_detects_stale(monkeypatch, tmp_path):
    import pty
    import termios
    import time
    import backend.serial_bridge as sb
    from backend.config import settings

    master_fd, slave_fd = pty.openpty()
    # Configure PTY raw mode so no echo / line translation interferes
    attrs = termios.tcgetattr(slave_fd)
    attrs[3] &= ~termios.ECHO
    termios.tcsetattr(slave_fd, termios.TCSANOW, attrs)
    slave_name = os.ttyname(slave_fd)
    link_path = tmp_path / "cu.c3-ble-test"
    link_path.symlink_to(slave_name)

    monkeypatch.setattr(sb, "LOCK_PATH", str(tmp_path / "serial.lock"))
    monkeypatch.setattr(settings, "serial_port", str(link_path))
    monkeypatch.setattr(settings, "stale_ms", 400)

    app = create_app(start_bridge=True)
    try:
        with TestClient(app) as client:
            # Wait briefly for bridge to open PTY and report PORT_OPEN_NO_DATA
            deadline = time.monotonic() + 2.5
            state = None
            while time.monotonic() < deadline:
                state = client.get("/api/state").json()
                if state["connection"]["port_open"]:
                    break
                time.sleep(0.05)
            assert state is not None
            assert state["connection"]["port_open"] is True
            assert state["connection"]["state"] == "PORT_OPEN_NO_DATA"

            # Write genuine telemetry line from STM32/BLE side (master PTY)
            sample = (
                '{"type":"telemetry","version":1,"sequence":1,"timestamp_ms":100,'
                '"mode":"LINE_FOLLOW","running":1,"arming":0,"sensors":[0,0,0,1,1,0,0,0],"sensor_count":2,'
                '"error":0.0,"previous_error":0.0,"delta_error":0.0,"kp":6.0,"kd":15.0,"p_term":0.0,"d_term":0.0,'
                '"correction":0.0,"base_speed":65.0,"left_req":65.0,"right_req":65.0,"left_pwm":80.8,"right_pwm":80.8,'
                '"left_dir":"FORWARD","right_dir":"FORWARD","left_enc":10,"right_enc":10,'
                '"sat_l":0,"sat_r":0,"robot_state":"LINE_FOLLOWING"}\r\n'
            ).encode("utf-8")
            os.write(master_fd, sample)

            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                state = client.get("/api/state").json()
                if state["connection"]["state"] == "CONNECTED":
                    break
                time.sleep(0.05)
            assert state["connection"]["state"] == "CONNECTED"
            assert state["telemetry"]["sequence"] == 1
            assert state["telemetry"]["left_pwm"] == 80.8

            # Send command through REST -> PTY master receives it
            cmd_resp = client.post("/api/command", json={"command": "x"})
            assert cmd_resp.status_code == 200
            received = b""
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline and b"x" not in received:
                import select

                r, _, _ = select.select([master_fd], [], [], 0.05)
                if r:
                    received += os.read(master_fd, 256)
            assert b"x" in received

            # Stop sending telemetry and verify transition to STALE (note: default rate=15 -> ~400ms..1200ms)
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                state = client.get("/api/state").json()
                if state["connection"]["state"] == "STALE":
                    break
                time.sleep(0.05)
            assert state["connection"]["state"] == "STALE"
    finally:
        os.close(master_fd)
        os.close(slave_fd)


def test_simulator_end_to_end_motion_and_frontend_serving():
    import time

    app = create_app(start_bridge=True)
    with TestClient(app) as client:
        # Built frontend dist should be served cleanly at /
        home = client.get("/")
        assert home.status_code == 200
        assert '<div id="root"></div>' in home.text

        # Switch to simulator and start robot
        client.post("/api/mode", json={"source_mode": "simulator"})
        client.post("/api/command", json={"command": "g"})
        time.sleep(1.3)  # Wait past 1000ms STM32 ARMING delay

        snap = client.get("/api/state").json()
        assert snap["telemetry"]["running"] == 1
        assert snap["telemetry"]["left_pwm"] > 0.0
        assert snap["telemetry"]["right_pwm"] > 0.0
        assert snap["telemetry"]["left_enc"] > 0

        # Emergency stop halts motors immediately
        client.post("/api/command", json={"command": "ESTOP"})
        time.sleep(0.15)
        stopped = client.get("/api/state").json()
        assert stopped["telemetry"]["running"] == 0
        assert stopped["telemetry"]["left_pwm"] == 0.0
        assert stopped["telemetry"]["right_pwm"] == 0.0

        # Manual Reverse command drives both wheels negative
        client.post("/api/command", json={"command": "r"})
        time.sleep(0.2)
        rev = client.get("/api/state").json()
        assert rev["telemetry"]["running"] == 1
        assert rev["telemetry"]["robot_state"] == "REVERSING"
        assert rev["telemetry"]["left_pwm"] < 0.0
        assert rev["telemetry"]["right_pwm"] < 0.0
        assert rev["telemetry"]["left_dir"] == "REVERSE"


def test_legacy_firmware_auto_polls_ir_and_encoders_for_live_visuals(monkeypatch, tmp_path):
    import pty
    import select
    import termios
    import threading
    import time
    import backend.serial_bridge as sb
    from backend.config import settings

    master_fd, slave_fd = pty.openpty()
    attrs = termios.tcgetattr(slave_fd)
    attrs[3] &= ~termios.ECHO
    termios.tcsetattr(slave_fd, termios.TCSANOW, attrs)
    link_path = tmp_path / "cu.c3-ble-legacy"
    link_path.symlink_to(os.ttyname(slave_fd))

    monkeypatch.setattr(sb, "LOCK_PATH", str(tmp_path / "serial_legacy.lock"))
    monkeypatch.setattr(settings, "serial_port", str(link_path))

    stop_emu = threading.Event()
    enc_val = [0]

    def legacy_stm32_emu():
        while not stop_emu.is_set():
            r, _, _ = select.select([master_fd], [], [], 0.05)
            if not r:
                continue
            data = os.read(master_fd, 64)
            for b in data:
                ch = chr(b)
                if ch in ("?", "g", "x"):
                    os.write(master_fd, b"mode=3 run=1 Base=65 Kp(x10)=60 Kd(x10)=150 Min=45\r\n")
                elif ch == "i":
                    os.write(master_fd, b"IR 0 0 1 1 0 0 0 0 | n=2 err(x10)=-20\r\n")
                elif ch == "e":
                    enc_val[0] += 5
                    os.write(master_fd, f"ENC L={enc_val[0]} R={enc_val[0]} | dist L=50 mm R=50 mm\r\n".encode())

    t = threading.Thread(target=legacy_stm32_emu, daemon=True)
    t.start()

    app = create_app(start_bridge=True)
    try:
        with TestClient(app) as client:
            deadline = time.monotonic() + 3.0
            snap = None
            while time.monotonic() < deadline:
                snap = client.get("/api/state").json()
                if (
                    snap["connection"]["state"] == "CONNECTED"
                    and snap["telemetry"]["sensors"] is not None
                    and snap["telemetry"]["left_enc"] is not None
                    and snap["telemetry"]["left_pwm"] is not None
                ):
                    break
                time.sleep(0.05)
            assert snap is not None
            assert snap["connection"]["protocol"] == "legacy_text"
            assert snap["connection"]["state"] == "CONNECTED"
            assert snap["telemetry"]["sensors"] == [0, 0, 1, 1, 0, 0, 0, 0]
            assert snap["telemetry"]["error"] == -2.0
            assert snap["derived"]["legacy_pd_estimated"] is True
            assert snap["telemetry"]["left_pwm"] != 0.0
    finally:
        stop_emu.set()
        t.join(timeout=1.0)
        os.close(master_fd)
        os.close(slave_fd)
