# CFP: live IMU data

One ICM-20948 IMU on an Arduino Uno R3, sending data over USB to a laptop that shows it live, saves it, and checks it against our requirements. No filtering or processing on the laptop: raw counts are only converted to g and deg/s.

| File | What it does |
|---|---|
| `imu_uno/imu_uno.ino` | Runs on the Arduino. Reads the IMU every 10 ms (100 Hz) at ±16 g and ±2000 deg/s and sends one line per sample. |
| `imu_cfp.py` | Runs on the laptop. Live plot, saves `samples.csv`, writes `report.md` with pass/fail and figures. |

## Wiring

Header pins are soldered into the four I2C holes on the left side of the IMU board, then connected to the Uno with female-to-male jumper wires. Leave every other pin unconnected.

| IMU pin | Uno R3 pin |
|---|---|
| GND | GND |
| VIN | 3.3V |
| SDA | A4 |
| SCL | A5 |

## Setup (once)

1. **Arduino IDE:** Library Manager → install **SparkFun 9DoF IMU Breakout - ICM 20948**.
2. Open `imu_uno/imu_uno.ino`, choose **Tools → Board → Arduino Uno** and the right port, then click **Upload**.
3. Check it works: open **Serial Monitor** at 115200 baud. You should see `# ICM-20948 ready` followed by lines of numbers. Lying flat, the 5th number (az) should be about 2048, which is 1 g. Then **close the Serial Monitor**, because only one program can use the port at a time.
4. **VS Code:** open this folder, press Ctrl+Shift+P → **Python: Create Environment → Venv**, and tick `requirements.txt`.

## Running

1. Plug in the Arduino and make sure the Arduino IDE's Serial Monitor is closed.
2. In the VS Code terminal run `python imu_cfp.py --notes "frame, left side, teammate pushing"` (the notes are optional). The script finds the Arduino's port by itself.
3. Move the sensor. The live plot and terminal update as data arrives.
4. Stop with **Ctrl+C** or by closing the plot window. Results print in the terminal.
5. Open `runs/<date>_<time>/report.md` and press **Ctrl+Shift+V** to view it with the figures.

Options: `--seconds 60` stops automatically, `--no-plot` turns off the live plot (screen delay R10 is then not measured), and `--port COM5` picks the port yourself if the script can't find it (it lists the ports it sees).

## What it checks

| Requirement | Needs |
|---|---|
| R5 Sampling rate (timed with the laptop's clock) | ≥ 100 Hz |
| R5 Regularity: gaps within ±1 ms of 10 ms *(proposed)* | ≥ 95% |
| Missed samples, from gaps in the sample numbers *(proposed)* | ≤ 1% |
| R10 Screen delay, sample read → on screen, 95th percentile | ≤ 1 s |
| R17 Every sample time-stamped in the CSV | pass |

Not tested in this prototype: wireless transfer (R11), and several sensors and their timing (R8, R9). Those come with the XIAO nRF52840 Sense version. Thresholds are at the top of `imu_cfp.py`.

## Notes

**Low-pass filter.** The sensor's built-in ~24 Hz low-pass filter is on (`USE_LOW_PASS` in the `.ino`). It runs inside the IMU chip, before the Arduino reads the data. The Arduino samples at 100 Hz, so anything faster than 50 Hz (the Nyquist frequency) would alias into fake slower motion. The cutoff sits well below 50 Hz because the filter fades out gradually rather than stopping sharply, and well above the ~6 Hz content of wheelchair propulsion (DiGiovine et al.), so nothing we need is lost.

**Mounting.** Keep the IMU-to-Uno wires short (under about 20 cm) and put the length in the USB cable (up to about 3 m). Tape or zip-tie the IMU board flat and tight to the frame, because any wobble shows up in the data. Photograph it so you know which way the A/G axes (marked on the board) point.
