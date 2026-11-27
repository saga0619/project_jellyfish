# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

Python control system for a physical installation: a Modbus-RTU serial servo ("motor", wave/swing motion), a CAN-bus AK809 motor ("train", velocity profiles along a track), and an Arduino (limit switches in, LED/prism outputs). Comments, logs and README are in Korean. There is no test suite, linter, or build step; everything requires real hardware (`/dev/ttyMOTOR`, `/dev/ttyARDUINO`, `can0`).

## Running

```bash
pip install PyQt5 PyYAML pyserial python-can "pymodbus>=3.8"   # pymodbus is missing from README

python3 main.py                 # GUI (loads resources/mainwindow.ui via uic)
python3 main.py --headless      # headless; this is what jellyfish.service runs
python3 main.py --no-homing     # disable auto-homing on startup (bit2 switch triggers it instead)
python3 run_headless.py         # older standalone headless script (waits for Arduino bit2, then runs once)

sudo ./udev/activate_can.sh     # bring up can0 via slcand (hardcodes /dev/ttyACM6)
journalctl -u jellyfish -f      # service logs
```

The README and `jellyfish-gui.desktop` reference `main_gui.py`, which no longer exists; the GUI entry point is `main.py`. `deprecated/main_depr.py` is old code and should not be changed.

## Architecture

Three layers:

- **`drivers/`**: thin hardware access. `motor_driver.Driver` writes Modbus registers (PR-mode homing/move via `0x6200`/`0x6208` blocks, triggered by writing to `0x6002`) and has the degree/count conversion constants (`GEARRATIO=70`, `CNT2DEG`, `DEG2CNT`, target limits). `train_driver.AK809Motor` sends extended-ID CAN velocity frames in ERPM and parses status frames.
- **`src/` workers**: the real-time control loops.
  - `MotorWorker` (~60 Hz) and `TrainWorker` (400 Hz) run as **`multiprocessing.Process`** to avoid the GIL. The driver is created *inside* the child process. Communication uses two `mp.Queue`s: `send_command(dict)` puts `{'type': ..., ...}` onto the command queue. The child drains the status queue before every put, so `get_status()` always returns only the latest snapshot.
  - `ArduinoWorker` is a **`threading.Thread`** (100 Hz). It uses a request/response serial protocol with a CRC-8 (poly 0x07) trailer and an 8-byte response. Call `connect()` before `start()`.
  - Command names differ per worker: motor uses `homing`, `move`, `estop`, `wave_start`, `wave_stop`, `stop`. Train uses `start_homing`, `stop_homing`, `start_profile`, `stop_profile`, `send_velocity`, `wave_start`, `wave_stop`, `update_switch_status`, `stop_process`. To add a command, add a branch to the `cmd_type` if/elif chain inside the `*_worker_process` function.
- **`main.py` orchestration**: `MainWindow` (GUI, driven by a `QTimer` calling `on_tick`) and `HeadlessWorker` (a class defined *inside* `main()`, 20 Hz loop) each implement their own connect/retry/LED-state/switch-handling logic. `CoreWorker` was meant to share this logic but isn't used anywhere. A behavior change in one mode usually has to be repeated in the other.

### Arduino switch bits drive the train

The orchestrator forwards `switch_states` from Arduino to the train every loop (`update_switch_status`), and the train state machine depends on it:
- bit0 / bit1: rail-end limit switches. The rail is a steep incline (60-70°); bit0 is the bottom and +direction goes **up**. Train homing switches from FAST to SLOW on bit0. If `start_profile` arrives when bit0 is not set, the worker first returns the train to the bottom (`RETURN_*` phases) and then starts the profile. With `protection.auto_recover: false`, it rejects the command instead. Profile phases (`ACCEL1 → A_HOLD → ACCEL2 → HOLD → DECEL1 → A_HOLD2 → DECEL2 → STOP → …`, repeating with direction reversal) move to DECEL2 early when the switch at the travel end is hit.
- bit2: system run signal, checked by level in headless mode. While bit2 is ON and the sequence hasn't started, the wave and train profile start once auto-homing has run in this session, at least 3 s after the homing command (the drive's homing-done bit can be stale from a previous run), and both homings are done. bit2 going OFF → `wave_stop` + `stop_profile`. The GUI still uses the older edge-triggered logic.

**Stop behavior is intentional:** after `stop_profile` (bit2 OFF), the worker sends velocity 0 once and then nothing. The AK motor releases (current 0), and the train coasts down the incline under gravity into a damper at the bottom. Do not add a continuous velocity-0 hold in IDLE.

### Train protection

Train protection runs inside the worker process and reads `train.protection` in `config.yaml`:
- **Two-level over-current:** `instant_current` trips immediately. `sustained_current` trips only after it has held for `sustained_time`.
- **Optional over-temperature limit:** `max_temperature`, disabled when `null`.
- **Auto-recovery after an over-current stop during a profile:** the worker waits (`RECOVER_WAIT`), returns to the bottom (`RETURN_*`), and restarts the profile, up to `max_recoveries` times. A completed one-way trip resets the count. When recovery is exhausted, or after an over-temperature stop, the phase becomes `FAULT`.
- **Status during recovery:** `profile_running` stays `True` during return and recovery, so an upstream `stop_profile` still cancels it.
- **Current logging:** when the phase changes, the worker logs the peak and average current of the previous phase (`Current [HOLD]: peak=..., avg=...`).

The motor is a CubeMars AK80-9 KV100 with a V2.1 driver board (about 10.3 A rated, 22.3 A peak).

### Wing motor worker

- **Wave start angle:** when `wave_start` includes `start_angle` (from `motor.wave.start_angle` in config), the worker first moves to that angle as one PR move at `approach_vel`. Then it starts the wave with its phase set so the trajectory begins there, on the rising side. During the move, status shows `wave_approaching: True`. If the wing hasn't arrived by the timeout, the wave starts from the current position. When `start_angle` is absent or `null`, the wave continues from the current `qdeg` instead of jumping to 0°.
- **Auto-reconnect:** if no poll has succeeded for `DISCONNECT_TIMEOUT`, the worker reports `connected: False` and keeps reopening the Modbus client. Error logs are throttled. After reconnecting, the wave realigns to the current position.
- **Do not set `run` to False on disconnect.** `main.py` treats a `run` True→False transition as "RUN switch off" and calls `sys.exit(0)`. Exit code 0 means systemd's `Restart=on-failure` does not restart the service.
- **First status:** status is pushed only after the first successful poll, because the connect checks in `main.py` treat an empty status as "not connected".

### Data recording (debug)

`src/recorder.py` (`CsvRecorder`) writes CSVs to `recordings/` (gitignored) when `recording.enabled` is true:
- `train_*.csv`: every train loop tick (~267 Hz in practice)
- `wing_*.csv`: every successful Modbus poll (~6 Hz)

Both use epoch `t`, so they can be lined up against each other. Files rotate every hour and the oldest are deleted once the directory passes `max_total_mb`. `train.debug_log` adds a 1 s `[DEBUG]` journal line while the train moves.

Wing `qdot` (register 0x0B06) is in **motor rpm**, not cnt/s, despite the CSV column name. The GUI's °/s conversion for it is wrong.

### Torque descent start

When `profile.torque_descent.enabled` is set, the top reversal (STOP → going down) runs a `TORQUE_DOWN` phase instead of the velocity ACCEL1. The worker sends `send_current_a` (servo-mode current command, CAN id `1<<8 | motor_id`, int32 mA). The current starts at the holding current averaged over the top STOP and ramps down at `ramp_rate` to `min_current`, so gravity starts the descent. Once the downward speed reaches `a_velocity`, control switches to A_HOLD (velocity). If that speed isn't reached by `timeout`, or the train moves up instead, control falls back to ACCEL1 (velocity) from the current speed. **Min-velocity guard:** once the train has passed `min_velocity`, a drop back below it (a snag) switches to velocity control right away. ACCEL1 then starts from `v_cmd = min_velocity`, so the command never goes back toward 0. The CSV `i_cmd` column records the current command during this phase.

### Train timing caveat

Profile ramps add `accel * tick` per loop. The loop actually runs at about 267 Hz, not 400, so ramps take about 1.5× longer than nominal. `profile.down_accel1` (descent ACCEL1 only) is the exception: it uses real elapsed time. Hold times are wall-clock. At 3650 ERPM the output shaft turns about 115.9°/s, so one second of `hold_time` moves the top of travel by about 116° of integrated position.

### Config

`config.yaml` is loaded from the **current working directory** (relative path), so always run from the repo root. Code reads keys with `.get(..., default)`, and the defaults in code often differ from the YAML values, so check both. Motor wave position = `amplitude * (1 - cos(2πft))` degrees, re-sent at most every 40 ms.
