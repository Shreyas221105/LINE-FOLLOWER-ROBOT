"""Thread-safe serial manager for /tmp/cu.c3-ble (or USB VCP) + simulator mode switcher."""

from __future__ import annotations

import fcntl
import glob
import os
import queue
import threading
import time
from typing import Any

import serial

from .config import settings
from .metrics import RobotStateTracker
from .models import build_wire_command, format_params_set_wire
from .parser import parse_line
from .simulator import RobotSimulator

LOCK_PATH = "/tmp/line_followy_backend_serial.lock"


def discover_serial_ports() -> list[dict[str, Any]]:
    """Inspect expected BLE virtual port and macOS USB/cu ports without assuming they exist."""
    candidates: list[str] = []
    for p in ("/tmp/cu.c3-ble", "/tmp/c3-ble"):
        candidates.append(p)
    for pattern in ("/dev/cu.usbmodem*", "/dev/cu.usbserial*", "/dev/cu.SLAB*"):
        candidates.extend(sorted(glob.glob(pattern)))

    seen: set[str] = set()
    result: list[dict[str, Any]] = []
    for p in candidates:
        if p in seen:
            continue
        seen.add(p)
        lexists = os.path.lexists(p)
        exists = os.path.exists(p)
        is_link = os.path.islink(p)
        target = os.readlink(p) if is_link else None
        status = "ready" if exists else ("broken_symlink" if lexists else "missing")
        result.append(
            {
                "path": p,
                "exists": exists,
                "is_symlink": is_link,
                "target": target,
                "status": status,
                "kind": "ble_virtual" if "c3-ble" in p else "hardware_usb",
            }
        )
    return result


class RobotBridge:
    """Coordinates either real PySerial hardware link or standalone simulator loop."""

    def __init__(self, tracker: RobotStateTracker) -> None:
        self.tracker = tracker
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._tx_queue: queue.Queue[bytes] = queue.Queue(maxsize=128)
        self._ser: serial.Serial | None = None
        self._proc_lock_fd: Any = None
        self._worker_thread: threading.Thread | None = None
        self._sim = RobotSimulator(self._on_sim_line)
        self._last_ping_s: float = 0.0

    def start(self) -> None:
        if self._worker_thread and self._worker_thread.is_alive():
            return
        self._stop_event.clear()
        self._worker_thread = threading.Thread(target=self._run_loop, name="robot-bridge", daemon=True)
        self._worker_thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._worker_thread:
            self._worker_thread.join(timeout=2.0)
        self._close_serial()
        self._release_process_lock()

    def _acquire_process_lock(self) -> bool:
        if self._proc_lock_fd is not None:
            return True
        try:
            fd = open(LOCK_PATH, "a+", encoding="utf-8")
            fcntl.flock(fd.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            fd.seek(0)
            fd.truncate()
            fd.write(f"{os.getpid()}\n")
            fd.flush()
            self._proc_lock_fd = fd
            return True
        except OSError:
            return False

    def _release_process_lock(self) -> None:
        if self._proc_lock_fd is not None:
            try:
                fcntl.flock(self._proc_lock_fd.fileno(), fcntl.LOCK_UN)
                self._proc_lock_fd.close()
            except OSError:
                pass
            self._proc_lock_fd = None

    def _close_serial(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            except OSError:
                pass
            self._ser = None
        self.tracker.port_open = False

    def _on_sim_line(self, line: str) -> None:
        parsed = parse_line(line)
        if parsed is not None:
            self.tracker.ingest_message(parsed)

    def switch_source_mode(self, mode: str) -> None:
        with self._lock:
            if mode == self.tracker.source_mode:
                return
            self._close_serial()
            while not self._tx_queue.empty():
                try:
                    self._tx_queue.get_nowait()
                except queue.Empty:
                    break
            self.tracker.reset_runtime_telemetry()
            self.tracker.source_mode = mode
            if mode == "simulator":
                self._sim.reset_firmware()
                self.tracker.set_connection_state(
                    "SIMULATOR",
                    "Running standalone physics simulator (not connected to physical STM32)",
                )
                self._sim.emit_hello_and_params()
            else:
                self.tracker.set_connection_state("DISCONNECTED", f"Switching to hardware port {self.tracker.serial_port}")

    def configure_serial(self, port: str, baud_rate: int) -> None:
        with self._lock:
            self.tracker.serial_port = port
            self.tracker.baud_rate = baud_rate
            self._close_serial()
            if self.tracker.source_mode == "hardware":
                self.tracker.set_connection_state("DISCONNECTED", f"Reconfiguring serial port -> {port}")
                self.tracker.add_event("CONNECTION", "INFO", f"Serial target updated to {port} @ {baud_rate} baud")

    def send_command(self, command: str) -> dict[str, Any]:
        wire_bytes, normalized = build_wire_command(command)
        with self._lock:
            if self.tracker.source_mode == "simulator":
                self._sim.handle_command(normalized)
                return {"sent": True, "command": normalized, "mode": "simulator"}

            if self._ser is None or not self._ser.is_open:
                raise RuntimeError(
                    f"Cannot send command '{normalized}': serial port {self.tracker.serial_port} is not open"
                )
            if self.tracker.protocol_seen == "legacy_text" and (
                normalized in ("r", "f") or normalized.startswith(":DRIVE")
            ):
                raise RuntimeError(
                    "Unflashed original STM32 firmware does not support manual Reverse ('r') / Forward ('f'). Flash updated Core/Src/main.c via STM32CubeIDE (or use Motor Test Mode 1 step T3)."
                )
            try:
                self._tx_queue.put_nowait(wire_bytes)
            except queue.Full as exc:
                raise RuntimeError("Serial TX queue is full") from exc
            if normalized == "x":
                self.tracker.add_event("CONTROL", "WARN", "Emergency / Stop command ('x') queued to STM32")
            return {"sent": True, "command": normalized, "mode": "hardware"}

    def send_params_update(self, validated_values: dict[str, float]) -> dict[str, Any]:
        # Cross-check against currently confirmed bounds if one of min/max is updated alone
        eff_min = validated_values.get("motor_min_pct", self.tracker.confirmed_params.get("motor_min_pct") or 45.0)
        eff_max = validated_values.get("motor_max_pct", self.tracker.confirmed_params.get("motor_max_pct") or 100.0)
        if eff_min >= eff_max:
            raise ValueError(f"motor_min_pct ({eff_min}) must be strictly less than motor_max_pct ({eff_max})")

        wire_cmd = format_params_set_wire(validated_values)
        self.tracker.mark_params_pending(validated_values)
        res = self.send_command(wire_cmd)
        return {**res, "requested": validated_values}

    def _inspect_port_flags(self) -> tuple[bool, bool, str | None, bool]:
        port = self.tracker.serial_port
        lexists = os.path.lexists(port)
        exists = os.path.exists(port)
        is_link = os.path.islink(port)
        target = os.readlink(port) if is_link else None
        self.tracker.port_exists = exists
        self.tracker.port_is_symlink = is_link
        self.tracker.port_target = target
        return lexists, exists, target, is_link

    def _flush_tx(self) -> None:
        if self._ser is None or not self._ser.is_open:
            return
        while True:
            try:
                payload = self._tx_queue.get_nowait()
            except queue.Empty:
                break
            self._ser.write(payload)

    def _run_loop(self) -> None:
        rx_buf = bytearray()
        last_open_attempt = 0.0
        port_opened_at = 0.0
        last_legacy_poll_s = 0.0
        legacy_poll_idx = 0

        while not self._stop_event.is_set():
            if self.tracker.source_mode == "simulator":
                with self._lock:
                    self._sim.step()
                    self.tracker.check_pending_timeouts(settings.param_ack_timeout_ms)
                time.sleep(0.01)
                continue

            # Hardware serial mode
            self._inspect_port_flags()
            now_s = time.monotonic()

            if self._ser is None or not self._ser.is_open:
                if not self.tracker.port_exists:
                    msg = (
                        f"Stale BLE symlink at {self.tracker.serial_port} (start c3-ble/connect.py)"
                        if os.path.lexists(self.tracker.serial_port)
                        else f"Port {self.tracker.serial_port} not found (BLE bridge disconnected)"
                    )
                    self.tracker.set_connection_state("DISCONNECTED", msg)
                    time.sleep(0.35)
                    continue

                if (now_s - last_open_attempt) < 1.5:
                    time.sleep(0.1)
                    continue
                last_open_attempt = now_s
                self.tracker.reconnect_attempts += 1

                if not self._acquire_process_lock():
                    self.tracker.comm_errors += 1
                    self.tracker.set_connection_state(
                        "ERROR",
                        f"Another backend process holds {LOCK_PATH}; refusing concurrent access to {self.tracker.serial_port}",
                    )
                    time.sleep(1.0)
                    continue

                try:
                    ser = serial.Serial(
                        port=self.tracker.serial_port,
                        baudrate=self.tracker.baud_rate,
                        bytesize=serial.EIGHTBITS,
                        parity=serial.PARITY_NONE,
                        stopbits=serial.STOPBITS_ONE,
                        timeout=0.02,
                        write_timeout=0.5,
                        exclusive=True,
                    )
                    with self._lock:
                        self._ser = ser
                        self.tracker.port_open = True
                    rx_buf.clear()
                    port_opened_at = now_s
                    self.tracker.set_connection_state(
                        "PORT_OPEN_NO_DATA",
                        f"Serial port {self.tracker.serial_port} open; waiting for STM32 telemetry...",
                    )
                    # Probe STM32 parameters politely without altering motion
                    self._tx_queue.put_nowait(b":PARAMS\n?")
                except (serial.SerialException, OSError) as exc:
                    self.tracker.comm_errors += 1
                    self.tracker.port_open = False
                    self.tracker.set_connection_state("ERROR", f"Failed opening {self.tracker.serial_port}: {exc}")
                    time.sleep(0.5)
                    continue

            # Serial port is open: verify port link still exists (macOS PTY master may have exited)
            if not self.tracker.port_exists:
                self._close_serial()
                self.tracker.set_connection_state(
                    "DISCONNECTED",
                    f"Serial device {self.tracker.serial_port} disappeared (BLE bridge closed)",
                )
                time.sleep(0.35)
                continue

            # Serial port is open: write queued commands, read incoming lines, monitor staleness
            try:
                self._flush_tx()

                # Periodic lightweight :PING every 1s if comms watchdog is enabled on STM32
                wdog_ms = self.tracker.confirmed_params.get("comms_timeout_ms") or 0.0
                if wdog_ms > 0.0 and (now_s - self._last_ping_s) >= max(0.25, (wdog_ms / 1000.0) * 0.4):
                    self._last_ping_s = now_s
                    if self._tx_queue.empty():
                        self._tx_queue.put_nowait(b":PING\n")

                # If connected to unflashed original firmware (legacy_text), poll 'i' and 'e' at 4 Hz each
                if self.tracker.protocol_seen == "legacy_text" and (now_s - last_legacy_poll_s) >= 0.125:
                    last_legacy_poll_s = now_s
                    if self._tx_queue.empty():
                        poll_cmd = b"i" if (legacy_poll_idx % 2 == 0) else b"e"
                        legacy_poll_idx += 1
                        self._tx_queue.put_nowait(poll_cmd)

                waiting = self._ser.in_waiting if self._ser else 0
                chunk = self._ser.read(max(1, min(waiting, 512))) if self._ser else b""
                if chunk:
                    rx_buf.extend(chunk)
                    while b"\n" in rx_buf:
                        idx = rx_buf.index(b"\n")
                        raw_bytes = bytes(rx_buf[:idx])
                        del rx_buf[: idx + 1]
                        line = raw_bytes.decode("utf-8", errors="replace").strip("\r\n ")
                        parsed = parse_line(line)
                        if parsed is not None:
                            with self._lock:
                                self.tracker.ingest_message(parsed)

                # Update hardware connection health accurately
                now_ms = self.tracker.now_ms()
                last_telem = self.tracker.last_telemetry_wall_ms
                last_rx = self.tracker.last_rx_wall_ms
                rate_hz = self.tracker.confirmed_params.get("telem_rate_hz") or 15.0
                stale_limit = max(settings.stale_ms, int(3500.0 / max(1.0, rate_hz)))

                if last_telem is not None and (now_ms - last_telem) <= stale_limit:
                    self.tracker.set_connection_state(
                        "CONNECTED",
                        f"Receiving live STM32 telemetry via {self.tracker.serial_port}",
                    )
                elif last_telem is not None:
                    age_s = (now_ms - last_telem) / 1000.0
                    self.tracker.set_connection_state(
                        "STALE",
                        f"No STM32 telemetry for {age_s:.1f}s (port open; check BLE link or robot power)",
                    )
                elif last_rx is not None and (now_ms - last_rx) <= stale_limit:
                    self.tracker.set_connection_state(
                        "PORT_OPEN_NO_DATA",
                        "STM32 responded (params/ack), waiting for telemetry stream",
                    )
                elif (now_s - port_opened_at) > 2.5:
                    self.tracker.set_connection_state(
                        "PORT_OPEN_NO_DATA",
                        f"{self.tracker.serial_port} open, no STM32 data yet (verify BLE 'Running main loop!' & TX/RX wiring)",
                    )

                with self._lock:
                    self.tracker.check_pending_timeouts(settings.param_ack_timeout_ms)

            except (serial.SerialException, OSError) as exc:
                self.tracker.comm_errors += 1
                self._close_serial()
                self.tracker.set_connection_state("ERROR", f"Serial I/O error: {exc}")
                time.sleep(0.5)
