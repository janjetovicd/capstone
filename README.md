# CFP: live IMU data over Bluetooth (XIAO)

Each XIAO nRF52840 Sense reads its built-in IMU (LSM6DS3TR-C) at 100 Hz and sends the data over Bluetooth Low Energy. The laptop connects to all the sensors at once, plots them live, saves the raw data to CSV while recording, and checks it against our requirements. The older USB version in `imu-cfp/imu_uno` is no longer used.

| File (in `imu-cfp/xiao_ble`) | What it does |
|---|---|
| `xiao_ble.ino` | Runs on each XIAO: reads the IMU every 10 ms (±16 g, ±2000 deg/s, accelerometer filtered at ~23 Hz) and sends the samples and battery voltage over Bluetooth. |
| `imu_ble.py` | Runs on the laptop: live plot, `samples_<name>.csv` per sensor (written during the run), and `report.md` with pass/fail and figures. |
| `metrics.py` | Wheelchair metrics from the raw data (pushes, speed, distance, slope, elevation, surface), live next to `imu_ble.py` or on a saved run. |
| `test_imu_ble.py` | Test set: runs `imu_ble.py` against simulated sensors, no hardware needed. |

## Setup (once)

1. **Arduino IDE:** File → Preferences → Additional boards manager URLs, add `https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json`, then install **Seeed nRF52 Boards** in Boards Manager (not the "mbed-enabled" one).
2. Open `xiao_ble.ino`, set `NODE_NAME` to `"IMU-1"`, choose **Seeed XIAO nRF52840 Sense** and the port, and **Upload** (if it won't upload, double-press reset).
3. Serial Monitor at 115200 should show `# IMU-1 ready: ... (settings checked)`. Repeat for the second board with `"IMU-2"` and label the boards.
4. **VS Code:** in `imu-cfp/xiao_ble`, create a venv and run `pip install -r requirements.txt`. On a Mac, allow Bluetooth for VS Code / Terminal when asked.

**Battery:** solder the LiPo to the **BAT+ / BAT−** pads under the board, checking polarity against the board, not the wire colours. Until then the boards can run off USB (the battery voltage is then meaningless).

## Running

1. Power the boards (not connected to anything else, ie. a phone app).
2. Run `python imu_ble.py` (add `--no-metrics` when both sensors are on the frame, as in the CFP tape-vs-clamp setup).
3. Stop with **Ctrl+C** or by closing the plot. It also stops by itself if every sensor disconnects, and always saves.
4. Open `runs/<date>_<time>/report.md` and press **Ctrl+Shift+V**. Note the setup (sensor positions, mounting) next to the run folder name.

Other options: `--sensors IMU-1` for one sensor, `--taps` for the tap test.

**Tap test (R8, timing between sensors).** Fix both boards firmly to one rigid object, run `python imu_ble.py --taps`, wait 5 s, knock the object sharply about 15 times 2 s apart, then Ctrl+C. Both sensors feel each knock at the same instant, so any gap between their knock times is timing error.

## Wheelchair metrics

IMU-1 goes flat on the frame and IMU-2 on a rear wheel hub. Keep the chair still on level ground for the first 2 s (calibration).

1. Terminal 1: `python imu_ble.py --wheel-radius 0.30` (your measured radius).
2. Terminal 2, same folder: `python metrics.py --live --wheel-radius 0.30`.
3. Check directions once: rolling forward should give a positive speed (else add `--wheel-flip`), tipping back a positive slope (else try `--frame-forward -x`, `+y` or `-y`).

The metrics are also saved in `report.md`. To try different thresholds on a saved run, change them at the top of `metrics.py` and run `python metrics.py runs/<date>_<time>`. The thresholds are first guesses: check them against counted pushes, a ramp of known slope and known floors before quoting numbers.

## Battery test (R16)

Charge the LiPo fully, unplug USB, run `python imu_ble.py --sensors IMU-1`, and keep the laptop plugged in and awake. When the node dies the script stops and saves by itself; battery life is the time to that disconnect, and `battery_IMU-1.csv` has the discharge curve.

## What the report checks

| Check | Needs |
|---|---|
| R5 Sampling rate (timed with the laptop's clock) | ≥ 100 Hz |
| R5 Regularity, gaps within ±1 ms of 10 ms *(proposed)* | ≥ 95% |
| Missed samples, including messages lost over Bluetooth *(proposed)* | ≤ 1% |
| R10 Screen delay, 95th percentile | ≤ 1 s |
| R11 Data arrived wirelessly | pass |
| R17 CSV read back, one full row per sample | pass |
| Sensor health: no drop-outs, stalls or stuck values | no problems |
| R8 Tap test, worst knock (`--taps`) | ≤ 10 ms |

Thresholds are at the top of `imu_ble.py`.

## Tests

From `imu-cfp/xiao_ble` with the venv active: `python -m pytest test_imu_ble.py -v` (about a minute, no hardware). The top of `test_imu_ble.py` explains what the simulated sensors are based on and what the tests can't cover (the firmware and real Bluetooth, which need a run with the boards).

## Known limits

**Gyro filter:** the accelerometer is filtered at ~23 Hz against aliasing (we sample at 100 Hz, so anything above 50 Hz would fold back as fake motion). The gyro keeps the chip's default filtering, since its adjustable filter only exists at 800 Hz and above.

**R8 at 100 Hz:** each sensor looks every 10 ms, so the tap test can't resolve much below 10 ms. We should agree what sampling rate R8 applies to.

**Battery life:** the node never sleeps yet, so it won't last a full day.

**No reconnecting:** a sensor that drops out isn't reconnected; the run fails Sensor health instead.

**Laptop, not phone:** latency and loss need re-measuring with the phone app.
