<<<<<<< HEAD
# STM32G474RE Line-Following Robot — Real-Time Control & Telemetry Dashboard

Production-grade robotics control station for monitoring, tuning, visualizing, and debugging the NUCLEO-G474RE line-following robot over ESP32-C3 BLE UART (or direct ST-LINK USB VCP).

---

## 1. Verified Hardware & Firmware Architecture

All pin mappings and control equations match [`Core/Src/main.c`](Core/Src/main.c) and [`LIne_followy.ioc`](LIne_followy.ioc):

| Subsystem | Pin / Peripheral | Firmware Details |
|---|---|---|
| MCU | STM32G474RETx @ 170 MHz | `SYSCLK = 170 MHz`, `LOOP_MS = 5` (200 Hz PD loop) |
| IR Array (`S1..S8`) | `PA10, PB3, PB5, PB4, PA8, PA9, PC7, PB6` | RLS08 8-ch, `BLACK_IS_HIGH = 1`, weights `[-7, -5, -3, -1, +1, +3, +5, +7]` |
| Left Motor (L298N) | `IN1=PA6`, `IN2=PA5`, `ENA=PA7 (TIM3_CH2)` | 10 kHz PWM (`Prescaler=16`, `ARR=999`), `MOTOR_MIN_PCT=58%` deadzone lift |
| Right Motor (L298N) | `IN3=PA0`, `IN4=PA1`, `ENB=PB10 (TIM2_CH3)` | 10 kHz PWM (`Prescaler=16`, `ARR=999`), `MOTOR_MIN_PCT=58%` deadzone lift |
| Encoders | `PB9` (Left), `PB8` (Right) (`EXTI9_5`) | Rising edge with 3 ms `DWT->CYCCNT` debounce, `20 PPR`, `Ø 65 mm` wheels |
| Ultrasonic (HC-SR04) | `PB0` (**Arduino A3**, TRIG), `PA4` (**Arduino A2**, ECHO) | Non-blocking `EXTI4` + `DWT` ping every 60 ms (`PA4` is `TT_a` 3.3V max — use 1kΩ/2kΩ divider on 5V ECHO!) |
| Buzzer (`KY-012` / `KY-006`) | `PC1` (**Arduino A4**, `TIM1_CH2` / GPIO), `GND`, `3V3/NC` | Obstacle alarm beep (`0=OFF`, `1=Active DC`, `2=Passive 2.4kHz`, `3=Dual Auto`) + `:BEEP` test |
| BLE UART (`USART1`) | `PC4 (TX)`, `PC5 (RX)` @ 115200 8N1 | Connected to ESP32-C3 BLE NUS bridge (`/tmp/cu.c3-ble`) |
| USB VCP (`LPUART1`) | `PA2 (TX)`, `PA3 (RX)` @ 115200 8N1 | Mirrored debug/control via ST-LINK VCP (`USE_VCP = 1`) |
| User Button | `PC13` (B1) | Start/stop in Mode 3, next step in Mode 1, clear encoders in Mode 2 |

### Firmware PD Controller Law

Verified directly in [`Core/Src/main.c`](Core/Src/main.c):

```c
correction = kp * err + kd * (err - prevError); // unscaled by dt (5 ms loop)
MotorSet(SIDE_LEFT,  effBase + corr);
MotorSet(SIDE_RIGHT, effBase - corr);
```

- `err > 0`: line is to the right → left wheel driven faster (`effBase + corr`) → robot steers right.
- `err < 0`: line is to the left → right wheel driven faster (`effBase - corr`) → robot steers left.
- `MotorSet(..., useMin=1)` maps `[1..100]%` requested speed onto `[motor_min_pct..motor_max_pct]` (`58%..100%` by default). The dashboard displays **both** requested speed (`left_req`/`right_req`) and actual timer PWM duty (`left_pwm`/`right_pwm`).
- Grid navigation & 90° corners: prioritizes straight paths at grid crossings (`Left+Straight`, `Right+Straight`, `+`) via `JUNCTION_PROBE`, and executes timed/sensor-aligned `SHARP_TURN_90_L` / `SHARP_TURN_90_R` pivots at single-path 90° corners.
- Ultrasonic HC-SR04 (`TRIG = PB0 / A3`, `ECHO = PA4 / A2`) pauses forward motion (`OBSTACLE_DETECTED`) within `obstacle_stop_cm` (default `18 cm`), triggers the `PC1` (`A4`) buzzer alarm, and marks the obstacle coordinate on the dashboard's **2D Path Trace & `robot_path.csv`**.

---

## 2. Communication Pipeline

```text
STM32G474RE (USART1 PC4/PC5, 115200 8N1)
   -> ESP32-C3 BLE (Nordic UART Service)
   -> macOS ../c3-ble/connect.py (ble-serial -> /tmp/cu.c3-ble)
   -> Python FastAPI + PySerial Bridge (backend/)
   -> WebSocket (/ws) + REST (/api/*)
   -> React + TypeScript + uPlot + Canvas Dashboard (frontend/)
```

- The Python backend uses an exclusive process file lock (`/tmp/line_followy_backend_serial.lock`) and `pyserial(..., exclusive=True)` so no other serial monitor conflicts over `/tmp/cu.c3-ble`.
- Do **not** run `miniterm` or another serial terminal on `/tmp/cu.c3-ble` at the same time as the backend.

---

## 3. Project Layout

- [`Core/Src/main.c`](Core/Src/main.c) — Updated STM32 firmware (non-blocking interrupt TX/RX + NDJSON v1 telemetry + legacy compatibility)
- [`firmware_changes/`](firmware_changes/README.md) — Exact patch (`main.c.patch`) and NDJSON protocol v1 specification
- [`backend/`](backend/) — FastAPI + WebSocket server, PySerial BLE bridge, robust parser (`v1_json` + legacy text), derived metrics, CSV recording, and standalone simulator
- [`frontend/`](frontend/) — React + TypeScript + Vite + Tailwind CSS + uPlot real-time engineering UI
- [`requirements.txt`](requirements.txt) — Python dependencies
- [`package.json`](package.json) — Convenience scripts
- [`.env.example`](.env.example) — Environment variables template

---

## 4. macOS Installation & Startup

### Step A — Flash Updated STM32 Firmware (Recommended)

Open the project in **STM32CubeIDE**, build (`Cmd+B`), and flash to the NUCLEO-G474RE.  
Or compile from CLI:

```sh
PATH="/Applications/STM32CubeIDE.app/Contents/Eclipse/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.macosaarch64_1.0.0.202602081740/tools/bin:$PATH" make -C Debug -j4 all
```

*(Note: The backend also parses legacy text lines `mode=...`, `IR ...`, `ENC ...` if running unmodified firmware, though full 15 Hz PID/motor telemetry requires the updated firmware.)*

### Step B — Setup Backend & Frontend Dependencies

```sh
# 1. Python backend virtualenv
python3 -m venv backend/.venv
./backend/.venv/bin/pip install -r requirements.txt

# 2. Frontend npm packages & production bundle
npm --prefix frontend install
npm --prefix frontend run build
```

### Step C — Connect ESP32-C3 BLE Bridge (`C3-XZRR`)

In Terminal 1 (using your existing `../c3-ble` tool):

```sh
cd /Users/nikhilsharma/Desktop/c3-ble
./.venv/bin/python connect.py XZRR
```

Wait until `ble-serial` prints `Device connected` / `Running main loop!` and exposes `/tmp/cu.c3-ble`.

### Step D — Start the Dashboard

**Option 1: Single-Command Production Server (Recommended)**

In Terminal 2 (from `/Users/nikhilsharma/Desktop/LIne_followy`):

```sh
./backend/.venv/bin/python -m backend.main
```

Then open **http://127.0.0.1:8765** in your browser.

**Option 2: Development Mode (Vite HMR + FastAPI)**

Terminal 2:
```sh
./backend/.venv/bin/python -m backend.main
```

Terminal 3:
```sh
npm --prefix frontend run dev
```

Then open **http://localhost:5173** in your browser.

---

## 5. Simulator Mode vs Hardware Mode

- By default, the dashboard boots in **Hardware** mode monitoring `/tmp/cu.c3-ble`. If the port is missing, it accurately reports `BLE DISCONNECTED` and shows `—` placeholders (never fake data).
- To test the dashboard without physical hardware connected, click **Simulator** in the top header.
- Simulator mode displays an unmistakable violet **SIMULATOR MODE ACTIVE** banner at the top of the screen and models the exact 200 Hz STM32 PD law, `MOTOR_MIN_PCT` deadzone lift, 20 PPR encoders, curved track, sharp turns, intersection, and line-loss recovery.
- **Safety:** Neither Hardware mode nor Simulator mode auto-starts motors when opening or refreshing the page. Press **START** (`g`) intentionally, and use **E-STOP** (`Esc` or red header button) to stop immediately. Keep a physical power/battery switch accessible at all times.

---

## 6. Running Tests

```sh
# Backend parser, bounds validation, PTY serial bridge, API & simulator tests
./backend/.venv/bin/python -m pytest -v backend/tests

# Frontend TypeScript check & production build
npm --prefix frontend run build

# STM32 firmware compile verification
PATH="/Applications/STM32CubeIDE.app/Contents/Eclipse/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.macosaarch64_1.0.0.202602081740/tools/bin:$PATH" make -C Debug -j4 all
```

---

## 7. Troubleshooting

| Symptom | Cause & Fix |
|---|---|
| `BLE DISCONNECTED` (`Port /tmp/cu.c3-ble not found`) | `connect.py` is not running or BLE adapter is unpowered. Run `/Users/nikhilsharma/Desktop/c3-ble/.venv/bin/python /Users/nikhilsharma/Desktop/c3-ble/connect.py XZRR`. |
| `PORT OPEN / NO STM32 DATA` | `ble-serial` created `/tmp/cu.c3-ble` PTY, but BLE hasn't finished subscribing or Nucleo `USART1` TX (`PC4`) / RX (`PC5`) wiring/power is off. Check `connect.py` terminal for `Running main loop!`. |
| `TELEMETRY STALE` | BLE connection dropped or STM32 telemetry was disabled (`:TELEM 0`). Click `Read Params (?)` or check ESP32 power. |
| `Another backend process holds ...` | Stop any second instance of `backend.main` or close `miniterm` / CubeIDE Serial Monitor if open on the same port. |
| Using direct ST-LINK USB cable instead of BLE | Go to **Diagnostics & Logs**, click **Scan Ports**, and select `/dev/cu.usbmodem*` (`LPUART1`, 115200 baud). |
| Wheel RPM stays `0` while PWM > 45% (`STALL_SUSPECTED`) | Robot wheels are stalled, battery voltage is low, or `PB8`/`PB9` encoder wires are disconnected. |
| Robot oscillates rapidly on straight track | Lower `Kp` (e.g. `6.0 -> 4.5`) or increase `Kd` (e.g. `15.0 -> 20.0`) using the PD tuning sliders. |
=======
# LINE-FOLLOWER-ROBOT
>>>>>>> 709abe03c8438acb495a39d9713c865904601e8a
