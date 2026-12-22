# STM32G474RE Firmware Changes & Telemetry Protocol v1

The updated user logic resides strictly inside `/* USER CODE BEGIN 0 */ ... /* USER CODE END 0 */` of [`Core/Src/main.c`](../Core/Src/main.c), preserving all STM32CubeMX pin assignments, timer configurations, encoder EXTI handlers, and original single-character commands.

See [`main.c.patch`](main.c.patch) for the exact unified diff against the original firmware.

## Summary of Changes

1. **Non-blocking UART I/O (`USART1` BLE + `LPUART1` ST-LINK VCP)**:
   - Uses `HAL_UART_Receive_IT` + 256-byte RX ring buffer on `USART1` (`PC4`/`PC5`, 115200 baud) using the already-enabled `USART1_IRQn`, plus non-blocking polling on `LPUART1` (`PA2`/`PA3`).
   - Uses `HAL_UART_Transmit_IT` + 2048-byte TX ring buffer on `USART1` and non-blocking `TXE` drain on `LPUART1`, ensuring the 200 Hz (`LOOP_MS = 5`) PD control loop never stalls waiting on UART transmission.
   - Drops periodic telemetry frames safely when the TX ring buffer nears capacity so emergency stops, command ACKs, and events always fit.
2. **Instant Safety & Emergency Stop**:
   - `'x'` and `0x18` (CAN) / `'!'` execute immediate `MotorStopAll()`, including aborting `ModeMotorTest()` mid-step via `MotorTestWait()`.
   - Optional comms watchdog (`comms_timeout_ms`, default `0` = disabled so standalone B1 button operation still works; configurable `0..10000 ms`).
   - Robot always boots idle (`running = 0`) and never auto-starts on UART/BLE connect.
3. **Structured NDJSON v1 Telemetry & Parameter Readback**:
   - Emits `hello`, `params`, `telemetry`, `ack`, and `event` JSON lines (fixed-point integer formatting safe with `--specs=nano.specs`).
   - Exposes both **requested motor command %** (`left_req`, `right_req`) and **actual applied PWM duty %** (`left_pwm`, `right_pwm` after `motor_min_pct` deadzone remapping and `TIM3_CH2` / `TIM2_CH3` clamping), plus saturation flags (`sat_l`, `sat_r`).
   - Preserves the exact firmware PD equation:
     `correction = kp * error + kd * (error - previousError)` (unscaled by `dt`, 5 ms loop).
   - Allows disabling telemetry (`:TELEM 0`) without affecting robot operation.

## NDJSON Protocol v1 Reference

### STM32 -> Host (`\r\n` terminated JSON)

- **`hello`**: `{"type":"hello","version":1,"firmware":"line_followy_g474","timestamp_ms":12,"ppr":20,"wheel_mm":65}`
- **`params`**: `{"type":"params","version":1,"timestamp_ms":...,"mode":3,"running":0,"base_speed":65.0,"kp":6.00,"kd":15.00,"search_speed":40.0,"motor_min_pct":45.0,"motor_max_pct":100.0,"stop_on_all_black":0,"left_trim":1.00,"right_trim":1.00,"sharp_turn_threshold":5.00,"sharp_turn_speed":0.0,"telem_enabled":1,"telem_rate_hz":15,"comms_timeout_ms":0,"pulses_per_rev":20,"wheel_diameter_mm":65}`
- **`telemetry`**: `{"type":"telemetry","version":1,"sequence":1001,"timestamp_ms":...,"mode":"LINE_FOLLOW","running":1,"arming":0,"sensors":[1,1,0,0,0,0,1,1],"sensor_count":4,"error":-2.50,"previous_error":-1.50,"delta_error":-1.00,"kp":6.00,"kd":15.00,"p_term":-15.00,"d_term":-15.00,"correction":-30.00,"base_speed":65.0,"left_req":35.0,"right_req":95.0,"left_pwm":64.2,"right_pwm":97.2,"left_dir":"FORWARD","right_dir":"FORWARD","left_enc":1200,"right_enc":1185,"sat_l":0,"sat_r":0,"robot_state":"TURNING_LEFT"}`
- **`ack`**: `{"type":"ack","version":1,"timestamp_ms":...,"cmd":"set","ok":true,"detail":"updated"}`
- **`event`**: `{"type":"event","version":1,"timestamp_ms":...,"event":"MOTOR_TEST","step":0,"detail":"T0: LEFT forward","left_enc":0,"right_enc":0}`

### Host -> STM32 Commands

- **Legacy single-character commands (preserved + reverse)**:
  `g` (go), `r` (reverse both motors), `f` (manual forward), `x` (stop/E-stop), `0` (sensor test), `1` (motor test), `2` (encoder test), `3` (line follow mode), `+`/`-` (`baseSpeed ± 5`), `q`/`a` (`kp ± 0.5`), `w`/`s` (`kd ± 1`), `c` (clear encoders), `e` (read encoders), `i` (read IR), `?` (read params).
- **Line-buffered commands (`\n` terminated)**:
  - `:SET <key>=<val>[,...]\n` — keys: `kp`, `kd`, `base`, `search`, `rev_spd`, `min_pwm`, `max_pwm`, `all_black`, `l_trim`, `r_trim`, `l_inv`, `r_inv`, `sharp_thr`, `sharp_spd`, `turn90`, `turn90_ms`, `junc_ms`, `obs_en`, `obs_cm`, `obs_res`, `rate`, `telem`, `wdog`
  - `:DRIVE <left_pct>,<right_pct>\n` — manual differential drive `[-100..100]` (`MODE_MANUAL = 4`)
  - `:TELEM 0|1\n`
  - `:RATE <1..25>\n`
  - `:RESET\n` (restores compile-time defaults)
  - `:PARAMS\n` (requests `hello` + `params`)
  - `:PING\n` (updates watchdog timestamp and returns `ack`)

## Building & Flashing

1. Open `/Users/nikhilsharma/Desktop/LIne_followy` in **STM32CubeIDE**, build (`Cmd+B`), and flash (`Run` / `Debug`) to the NUCLEO-G474RE.
2. Or build from CLI using STM32CubeIDE's GNU ARM toolchain:
   ```sh
   PATH="/Applications/STM32CubeIDE.app/Contents/Eclipse/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.macosaarch64_1.0.0.202602081740/tools/bin:$PATH" make -C Debug -j4 all
   ```
