# CFP: live IMU data over Bluetooth (XIAO)

Wireless version of the Uno setup in `README.md`. Each XIAO nRF52840 Sense reads its built-in IMU (LSM6DS3TR-C) at 100 Hz and sends the data over Bluetooth Low Energy (BLE). The laptop connects to all of them at once, shows them live side by side, saves the data, and checks it against our requirements. No filtering or processing on the laptop yet: raw counts are only converted to g and deg/s.

| File | What it does |
|---|---|
| `imu-cfp/xiao_ble/xiao_ble.ino` | Runs on each XIAO. Reads the IMU every 10 ms (±16 g, ±2000 deg/s), sends 5 samples per BLE message, and the battery voltage every 5 s. |
| `imu-cfp/xiao_ble/imu_ble.py` | Runs on the laptop. Live plot, one `samples_<name>.csv` per sensor, `report.md` with pass/fail and figures. |

## What changed from the Uno version

| | Uno + ICM-20948 | XIAO |
|---|---|---|
| Link to laptop | USB, one line of text per sample | BLE, 5 samples per message as bytes |
| IMU | separate board, jumper wires | built in |
| Accel scale | 2048 counts = 1 g | 2049.2 counts = 1 g |
| Gyro scale | 16.4 counts = 1 deg/s | 14.29 counts = 1 deg/s |
| Node clock | `micros()` | 1 MHz hardware timer |
| Built-in low-pass filter | ~24 Hz | not set up yet |
| Sensors at once | 1 | 2 or more |
| Power | USB | USB or LiPo battery |

## Setup (once)

1. **Arduino IDE:** File → Preferences → Additional boards manager URLs, add `https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json`.
2. Boards Manager → install **Seeed nRF52 Boards** (not the "mbed-enabled" one, the code uses its Bluetooth library).
3. Open `imu-cfp/xiao_ble/xiao_ble.ino`, set `NODE_NAME` to `"IMU-1"`, choose **Tools → Board → Seeed nRF52 Boards → Seeed XIAO nRF52840 Sense** and the port, then **Upload**. If it won't upload, double-press the reset button and try again.
4. Check it works: **Serial Monitor** at 115200 should show `# IMU-1 ready`.
5. Repeat for the second board with `"IMU-2"`. Label the boards.
6. **VS Code:** open the `imu-cfp/xiao_ble` folder and create a venv from its `requirements.txt` (it adds `bleak` for Bluetooth).
7. **Mac:** allow Bluetooth for VS Code / Terminal when asked.

## Battery

Solder the LiPo to the **BAT+** and **BAT−** pads under the board. Check the polarity against the board, not the wire colours (it charges from USB-C). Until then the boards can run off the laptop's USB: the data still goes over Bluetooth, but ignore the battery voltage.

## Running

1. Power both boards. They shouldn't be connected to anything else (e.g. a phone app).
2. In the VS Code terminal run `python imu_ble.py --notes "IMU-1 frame, IMU-2 wrist, 1 m"` (notes are optional).
3. Move the sensors. The live plot and terminal update as data arrives.
4. Stop with **Ctrl+C** or by closing the plot window.
5. Open `runs/<date>_<time>/report.md` and press **Ctrl+Shift+V**.

Options: `--sensors IMU-1` for one sensor, `--seconds 60` stops automatically, `--no-plot` turns off the live plot (R10 is then not measured), `--taps` runs the tap test.

**Tap test (R8).** Fix both boards tightly to the same rigid object, run `python imu_ble.py --taps --seconds 40`, wait 5 s, then knock the object sharply about 15 times, 2 s apart. Both sensors feel each knock at the same moment, so any difference is timing error.

## What it checks

| Requirement | Needs |
|---|---|
| R5 Sampling rate (timed with the laptop's clock) | ≥ 100 Hz |
| R5 Regularity: gaps within ±1 ms of 10 ms *(proposed)* | ≥ 95% |
| Missed samples, including messages lost over BLE *(proposed)* | ≤ 1% |
| R10 Screen delay, sample read → on screen, 95th percentile | ≤ 1 s |
| R11 Data arrived wirelessly | pass |
| R17 Every sample time-stamped in the CSV | pass |
| R8 Same knock on two sensors, worst case (`--taps`) | ≤ 10 ms |

Thresholds are at the top of `imu_ble.py`.

## Notes

**Low-pass filter.** The Uno version's ~24 Hz filter isn't set up on this chip yet, so vibration above 50 Hz can alias into fake slower motion. Propulsion is around 6 Hz, so this mainly matters on bumpy floors.

**R8 at 100 Hz.** Each sensor only looks every 10 ms, so the tap test can't resolve much below 10 ms. We should agree what sampling rate R8 applies to.

**Battery life (R16).** The node never sleeps right now. Fine for the CFP, but it needs to sleep between samples to last a full day.

**Laptop, not phone.** Latency and loss need re-measuring with the phone app. The BLE format stays the same.
