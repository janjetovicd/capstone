"""
imu_cfp.py - CFP live data script

Reads the IMU data that the Arduino Uno sends over USB (imu_uno.ino), shows it
live, saves it to CSV, and checks it against our requirements when you stop.

How to run:
    python imu_cfp.py

The script finds the Arduino's USB port by itself. If it can't (for example two
Arduinos are plugged in), it lists the ports it sees and you give one, e.g.
    python imu_cfp.py --port COM5

Options:
    --seconds 60 -> stop automatically after 60 s
    --no-plot -> no live plot (screen delay R10 is then not measured)
    --notes "..." -> setup notes saved in the report
Stop with Ctrl+C or by closing the plot window.

No filtering or processing: raw sensor counts are only converted to g and deg/s.
"""
import argparse
import csv
import time
from datetime import datetime
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import serial
from serial.tools import list_ports

# Sensor settings: these must match imu_uno.ino
BAUD = 115200 # USB serial speed (bits per second)
ACCEL_COUNTS_PER_G = 2048.0 # raw counts per 1 g at the ±16 g range
GYRO_COUNTS_PER_DPS = 16.4 # raw counts per 1 deg/s at the ±2000 deg/s range

# Requirements from the DHF1, with some newly proposed ones (for DHF2)
TARGET_HZ = 100 # R5: at least 100 samples per second
RATE_TOLERANCE_HZ = 0.5 # R5 passes from 99.5 Hz, to allow for normal clock error
REGULARITY_MIN_PCT = 95 # proposed: % of sample gaps that must be within ±1 ms of 10 ms
LOST_MAX_PCT = 1.0 # proposed: at most 1% of samples may go missing
SCREEN_DELAY_MAX_MS = 1000  # R10: data on screen within 1 s (95% of the time)

# Live plot settings
PLOT_WINDOW_S = 5 # the live plot shows the last 5 seconds
PLOT_EVERY_S = 0.1 # redraw the plot 10 times per second
COLORS = ["#2a78d6", "#eb6834", "#1baf7a"] # line colours for x, y, z

# Helper functions

def find_arduino_port():
    """
    Looks through the computer's USB serial ports for an Arduino.

    Parameters:
        none
    Returns:
        str: the port name (e.g. "COM5" on Windows, "/dev/cu.usbmodem14101" on Mac)
    Stops the script with a list of the ports it sees if it finds none, or more than one.
    """
    ports = list(list_ports.comports())
    arduinos = []
    for p in ports:
        text = f"{p.description} {p.manufacturer}".lower()
        # 0x2341 / 0x2A03 = official Arduino boards, 0x1A86 = common Uno clones (CH340 chip)
        if p.vid in (0x2341, 0x2A03, 0x1A86) or "arduino" in text:
            arduinos.append(p.device)
    if len(arduinos) == 1:
        return arduinos[0]

    listing = "\n".join(f"  {p.device}  ({p.description})" for p in ports) or "  (no serial ports found)"
    if not arduinos:
        problem = "Couldn't find an Arduino. Is it plugged in?"
    else:
        problem = "Found more than one Arduino."
    raise SystemExit(f"{problem}\nPorts on this computer:\n{listing}\n"
                     f"Pick one and run: python imu_cfp.py --port <name>")


def parse_line(raw):
    """
    Turns one line sent by the Arduino into numbers.

    Parameters:
        raw (bytes): one line as received, e.g. b"1234,5,-102,40,2048,10,-5,-9\\r\\n"
    Returns:
        list of 8 ints [t_us, n, ax, ay, az, gx, gy, gz], or None if the line is
        broken (wrong number of values, or not numbers)
    """
    parts = raw.decode(errors="ignore").strip().split(",")
    if len(parts) != 8:
        return None
    try:
        return [int(p) for p in parts]
    except ValueError:
        return None


def wait_for_header(ser):
    """
    Waits until the Arduino starts sending data. Opening the port restarts the
    Uno, which then prints a few notes (lines starting with #) and a header line.

    Parameters:
        ser (serial.Serial): the open USB connection to the Arduino
    Returns:
        nothing. Stops the script if no data arrives within 10 seconds.
    """
    start = time.time()
    while time.time() - start < 10:
        line = ser.readline().decode(errors="ignore").strip()
        if line.startswith("#"): # a note from the Arduino, show it
            print("Arduino:", line[1:].strip())
        if line.startswith("t_us"): # the header: data starts on the next line
            return
        if parse_line(line.encode()): # missed the header, but data is already arriving
            return
    raise SystemExit("No data from the Arduino. Check that imu_uno.ino is uploaded "
                     "and the Arduino IDE's Serial Monitor is closed.")

def setup_plot():
    """
    Opens the live plot window: acceleration on top, angular velocity below.

    Parameters:
        none
    Returns:
        fig (matplotlib Figure): the window
        lines_a (list of 3 Line2D): the x, y, z acceleration lines
        lines_g (list of 3 Line2D): the x, y, z angular velocity lines
    """
    plt.ion() # interactive mode: the window updates while the script runs
    fig, (ax_a, ax_g) = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    lines_a = [ax_a.plot([], [], color=c, label=k)[0] for c, k in zip(COLORS, "xyz")]
    lines_g = [ax_g.plot([], [], color=c, label=k)[0] for c, k in zip(COLORS, "xyz")]
    ax_a.set_ylim(-3, 3) # fixed axes so the plot doesn't jump around
    ax_a.set_ylabel("acceleration (g)")
    ax_g.set_ylim(-600, 600)
    ax_g.set_ylabel("angular velocity (deg/s)")
    ax_g.set_xlabel("seconds before newest sample")
    ax_g.set_xlim(-PLOT_WINDOW_S, 0)
    for ax in (ax_a, ax_g):
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper left", ncol=3)
    plt.show(block=False)
    return fig, lines_a, lines_g


def update_plot(fig, lines_a, lines_g, rows):
    """
    Redraws the live plot with the last PLOT_WINDOW_S seconds of data.

    Parameters:
        fig (matplotlib Figure): the window from setup_plot()
        lines_a, lines_g (lists of Line2D): the lines from setup_plot()
        rows (list of lists): all samples so far, each [laptop_time_s, t_us, n, ax, ay, az, gx, gy, gz]
    Returns:
        nothing
    """
    recent = np.array(rows[-PLOT_WINDOW_S * TARGET_HZ:], dtype=float)
    x = (recent[:, 1] - recent[-1, 1]) / 1e6 # seconds relative to the newest sample (newest = 0)
    for i in range(3): # i = 0, 1, 2 for x, y, z
        lines_a[i].set_data(x, recent[:, 3 + i] / ACCEL_COUNTS_PER_G)
        lines_g[i].set_data(x, recent[:, 6 + i] / GYRO_COUNTS_PER_DPS)
    n_rate = min(len(rows), TARGET_HZ)                       # look at the last ~1 s of samples
    span_s = (rows[-1][1] - rows[-n_rate][1]) / 1e6          # time they covered, by the Arduino's clock
    rate = (n_rate - 1) / span_s if span_s > 0 else 0        # samples per second
    fig.axes[0].set_title(f"Live IMU data   |   {rate:.0f} Hz   |   {len(rows)} samples", loc="left")
    fig.canvas.draw_idle()
    plt.pause(0.001) # gives the window a moment to actually redraw

def record(port, seconds, show_plot):
    """
    Reads samples from the Arduino until stopped, showing them live.

    Parameters:
        port (str): the Arduino's USB port
        seconds (float or None): stop after this many seconds, or None to run until stopped
        show_plot (bool): True to show the live plot
    Returns:
        rows (list of lists): every sample, as [laptop_time_s, t_us, n, ax, ay, az, gx, gy, gz]
            laptop_time_s = when the sample reached the laptop (seconds since start)
            t_us, n, ax..gz = exactly what the Arduino sent
        frames (list of lists): one entry per plot redraw, as
            [laptop time the frame was drawn (s), Arduino time t_us of the newest sample shown]
            Used to measure screen delay (R10). Empty if show_plot is False.
    """
    ser = serial.Serial(port, BAUD, timeout=0.05)
    print(f"Connected to {port}. Waiting for the Arduino to restart...")
    wait_for_header(ser)
    print("Recording. Press Ctrl+C or close the plot to stop.\n")

    rows = []
    frames = []
    fig = lines_a = lines_g = None
    if show_plot:
        fig, lines_a, lines_g = setup_plot()
    t0 = time.perf_counter() # laptop clock: high resolution and never jumps
    last_draw = 0.0 # when the plot was last redrawn
    last_print = 0.0 # when the terminal status line was last printed

    try:
        while True:
            # Read every line that has arrived and stamp it with the laptop time
            while ser.in_waiting:
                values = parse_line(ser.readline())
                if values: # skip broken lines (e.g. half a line at startup)
                    rows.append([time.perf_counter() - t0] + values)

            now = time.perf_counter() - t0
            if seconds and now >= seconds:
                break
            if show_plot and rows and now - last_draw >= PLOT_EVERY_S:
                if not plt.get_fignums(): # no plot window open, therefore it was closed
                    break
                update_plot(fig, lines_a, lines_g, rows)
                frames.append([time.perf_counter() - t0, rows[-1][1]])
                last_draw = now
            if rows and now - last_print >= 1:   # one status line per second in the terminal
                r = rows[-1]
                last_second = [row for row in rows if row[0] >= now - 1]   # samples that arrived in the last second
                missed = (r[2] - rows[0][2] + 1) - len(rows)               # sample numbers that never arrived so far
                print(f"{now:6.1f} s  {len(last_second):3d} Hz  missed {missed}   accel = "
                        f"({r[3]/ACCEL_COUNTS_PER_G:+.2f}, {r[4]/ACCEL_COUNTS_PER_G:+.2f}, {r[5]/ACCEL_COUNTS_PER_G:+.2f}) g   gyro = "
                        f"({r[6]/GYRO_COUNTS_PER_DPS:+6.1f}, {r[7]/GYRO_COUNTS_PER_DPS:+6.1f}, {r[8]/GYRO_COUNTS_PER_DPS:+6.1f}) deg/s")
                last_print = now
            if not show_plot:
                time.sleep(0.005) # without the plot, avoid spinning the CPU at 100%
    except KeyboardInterrupt: # Ctrl+C
        pass
    ser.close()
    plt.close("all")
    return rows, frames

def analyze(rows, frames):
    """
    Works out the numbers checked against the requirements.

    Parameters:
        rows (list of lists): samples from record()
        frames (list of lists): plot redraws from record()
    Returns:
        m (dict): the results, with keys
            samples, duration_s, rate_hz, median_gap_ms, regular_pct, longest_gap_ms,
            lost, lost_pct, screen_delay_ms (median, 95th percentile) or None, complete
        t_uno (numpy array): Arduino time of each sample in seconds, starting at 0
        dt (numpy array): time between consecutive samples in seconds
    """
    data = np.array(rows, dtype=float)
    arrival = data[:, 0] # laptop time each sample arrived
    n = data[:, 2] # sample numbers

    # Arduino time in seconds. micros() goes back to 0 after ~71 minutes, so add 2^32 if it does.
    steps = np.diff(data[:, 1])
    steps[steps < 0] += 2 ** 32
    t_uno = np.concatenate([[0], np.cumsum(steps)]) / 1e6
    dt = np.diff(t_uno)

    m = {"samples": len(data), "duration_s": t_uno[-1]}

    # R5: rate timed with the laptop's clock, so the Arduino's clock is checked independently.
    # Skip the first second: samples already waiting when recording starts all get the same arrival time.
    k = np.searchsorted(arrival, min(1.0, arrival[-1] / 2))
    m["rate_hz"] = (n[-1] - n[k]) / (arrival[-1] - arrival[k])

    m["median_gap_ms"] = np.median(dt) * 1000
    m["regular_pct"] = 100 * np.mean(np.abs(dt - 0.01) <= 0.001)   # gaps within 9-11 ms
    m["longest_gap_ms"] = dt.max() * 1000

    # Missed samples = sample numbers that never arrived
    expected = n[-1] - n[0] + 1
    m["lost"] = int(expected - len(n))
    m["lost_pct"] = 100 * m["lost"] / expected

    # R10 screen delay: from when a sample was read to when it was drawn.
    # The Arduino and laptop clocks don't agree exactly, so we line them up using the
    # fastest-arriving samples (USB only adds a few ms, so those are close to zero delay).
    # A straight-line fit handles the two clocks running at slightly different speeds.
    m["screen_delay_ms"] = None
    if frames:
        delay = arrival - t_uno # arrival time minus read time, plus an unknown clock offset
        chunks = np.array_split(np.arange(len(delay)), 10) # 10 equal pieces of the recording
        xs = [t_uno[c][np.argmin(delay[c])] for c in chunks] # fastest sample in each piece...
        ys = [delay[c].min() for c in chunks]
        slope, offset = np.polyfit(xs, ys, 1) # ...gives the clock offset over time
        f = np.array(frames, dtype=float)
        newest = (f[:, 1] - data[0, 1]) / 1e6 # Arduino time (s) of the newest sample in each frame
        screen = (f[:, 0] - (newest + offset + slope * newest)) * 1000
        m["screen_delay_ms"] = (np.median(screen), np.percentile(screen, 95))

    m["complete"] = not np.isnan(data).any() # R17: no missing values anywhere
    return m, t_uno, dt

def results(m):
    """
    Compares the measured numbers with the requirements.

    Parameters:
        m (dict): results from analyze()
    Returns:
        list of tuples (requirement, measured, needs, result), where result is
        "PASS", "FAIL", or "n/a" (not tested in this run)
    """
    checks = [
        ("R5 Sampling rate", f"{m['rate_hz']:.1f} Hz", f"≥ {TARGET_HZ} Hz",
         m["rate_hz"] >= TARGET_HZ - RATE_TOLERANCE_HZ),
        ("R5 Regularity (proposed)", f"{m['regular_pct']:.1f}%", f"≥ {REGULARITY_MIN_PCT}%",
         m["regular_pct"] >= REGULARITY_MIN_PCT),
        ("Missed samples (proposed)", f"{m['lost_pct']:.2f}%", f"≤ {LOST_MAX_PCT}%",
         m["lost_pct"] <= LOST_MAX_PCT),
    ]
    if m["screen_delay_ms"]:
        p95 = m["screen_delay_ms"][1]
        checks.append(("R10 Screen delay (95%)", f"{p95:.0f} ms", f"≤ {SCREEN_DELAY_MAX_MS} ms",
                       p95 <= SCREEN_DELAY_MAX_MS))
    else:                                        # run with --no-plot: nothing was drawn
        checks.append(("R10 Screen delay (95%)", "-", f"≤ {SCREEN_DELAY_MAX_MS} ms", None))
    checks.append(("R17 Raw data export", "yes" if m["complete"] else "no", "pass", m["complete"]))
    checks.append(("R11 Wireless, R8/R9 several sensors", "-", "-", None))    # not possible with this prototype

    table = []
    for requirement, measured, needs, passed in checks:
        if passed is None:
            result = "n/a"
        elif passed:
            result = "PASS"
        else:
            result = "FAIL"
        table.append((requirement, measured, needs, result))
    return table

def save_csv(rows, t_uno, path):
    """
    Saves every sample to a CSV file: raw counts plus values in g and deg/s.

    Parameters:
        rows (list of lists): samples from record()
        t_uno (numpy array): Arduino time of each sample in seconds, from analyze()
        path (Path): where to save the file
    Returns:
        nothing
    """
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["laptop_time_s", "arduino_time_s", "sample_num",
                    "ax_raw", "ay_raw", "az_raw", "gx_raw", "gy_raw", "gz_raw",
                    "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps"])
        for r, t in zip(rows, t_uno):
            acc = [v / ACCEL_COUNTS_PER_G for v in r[3:6]]
            gyr = [v / GYRO_COUNTS_PER_DPS for v in r[6:9]]
            # 4 decimals for g and 2 for deg/s match the sensor's resolution (~0.0005 g, ~0.06 deg/s)
            w.writerow([f"{r[0]:.4f}", f"{t:.6f}", r[2], *r[3:9],
                        *[f"{v:.4f}" for v in acc], *[f"{v:.2f}" for v in gyr]])


def save_figures(rows, t_uno, dt, folder):
    """
    Saves two figures for the slides: 10 s of recorded motion, and how evenly
    spaced the samples were.

    Parameters:
        rows (list of lists): samples from record()
        t_uno (numpy array): Arduino time of each sample in seconds
        dt (numpy array): time between consecutive samples in seconds
        folder (Path): the run folder to save into
    Returns:
        nothing (writes fig_signals.png and fig_intervals.png)
    """
    data = np.array(rows, dtype=float)

    # Figure 1: 10 s from the middle of the recording
    mid = t_uno[-1] / 2
    keep = (t_uno >= mid - 5) & (t_uno <= mid + 5)
    fig, (ax_a, ax_g) = plt.subplots(2, 1, figsize=(8, 5), sharex=True)
    for i in range(3):
        ax_a.plot(t_uno[keep], data[keep, 3 + i] / ACCEL_COUNTS_PER_G, color=COLORS[i], label="xyz"[i])
        ax_g.plot(t_uno[keep], data[keep, 6 + i] / GYRO_COUNTS_PER_DPS, color=COLORS[i], label="xyz"[i])
    ax_a.set_ylabel("acceleration (g)")
    ax_g.set_ylabel("angular velocity (deg/s)")
    ax_g.set_xlabel("time (s)")
    ax_a.set_title("Recorded IMU data (10 s from the middle)", loc="left")
    for ax in (ax_a, ax_g):
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right", ncol=3)
    fig.tight_layout()
    fig.savefig(folder / "fig_signals.png", dpi=200)
    plt.close(fig)

    # Figure 2: histogram of the gaps between samples (a single tall bar at 10 ms = perfectly regular)
    fig, ax = plt.subplots(figsize=(6, 3))
    ax.hist(np.clip(dt * 1000, 0, 30), bins=60, range=(0, 30), color=COLORS[0])
    ax.axvline(10, color="gray", linestyle="--") # the 10 ms target
    ax.set_yscale("log") # log scale so rare long gaps are still visible
    ax.set_xlabel("time between samples (ms)")
    ax.set_ylabel("count (log scale)")
    ax.set_title("Sample spacing (target 10 ms)", loc="left")
    fig.tight_layout()
    fig.savefig(folder / "fig_intervals.png", dpi=200)
    plt.close(fig)


def save_report(m, table, rows, folder, notes):
    """
    Writes report.md: the pass/fail table, what each result means, a data summary
    and the figures.

    Parameters:
        m (dict): results from analyze()
        table (list of tuples): pass/fail table from results()
        rows (list of lists): samples from record()
        folder (Path): the run folder to save into
        notes (str): setup notes from --notes (can be empty)
    Returns:
        nothing (writes report.md)
    """
    data = np.array(rows, dtype=float)
    acc = data[:, 3:6] / ACCEL_COUNTS_PER_G
    gyr = data[:, 6:9] / GYRO_COUNTS_PER_DPS

    L = [f"# CFP results: {folder.name}", ""]    # L = the report's lines
    if notes:
        L += [f"Setup: {notes}", ""]
    L += [f"{m['samples']} samples over {m['duration_s']:.1f} s from one ICM-20948 on an Arduino Uno R3, over USB.", "",
          "| Requirement | Measured | Needs | Result |", "|---|---|---|---|"]
    L += [f"| {a} | {b} | {c} | {d} |" for a, b, c, d in table]

    L += ["", "## What the results mean", "",
          f"**Sampling rate (R5).** {m['rate_hz']:.1f} samples per second reached the laptop, timed with the laptop's "
          f"own clock so the Arduino's clock is checked independently. Validated wheelchair studies used 100 Hz, and "
          f"pushing is only about 0.5-1 Hz, so 100 Hz captures it with plenty of margin.", "",
          f"**Regularity (R5, proposed).** {m['regular_pct']:.1f}% of the gaps between samples were within ±1 ms of "
          f"the 10 ms target (median {m['median_gap_ms']:.2f} ms, longest {m['longest_gap_ms']:.0f} ms). Even spacing "
          f"matters because uneven samples distort speeds and frequencies calculated later.", "",
          f"**Missed samples (proposed).** {m['lost']} sample numbers never arrived ({m['lost_pct']:.2f}%). The client "
          f"wants complete raw data, so this should be close to zero.", ""]
    if m["screen_delay_ms"]:
        med, p95 = m["screen_delay_ms"]
        L += [f"**Screen delay (R10).** From the moment a sample was read to the moment it was on screen: median "
              f"{med:.0f} ms, 95% of frames under {p95:.0f} ms. This includes USB transfer, the time samples wait "
              f"for the next redraw, and drawing itself.", ""]
    L += ["**Raw data export (R17).** Every sample in `samples.csv` has an Arduino timestamp, a laptop timestamp, a "
          "sample number, raw counts and values in g and deg/s.", "",
          "**Not tested in this prototype.** Wireless transfer (R11) and timing between several sensors (R8, R9) need "
          "the wireless multi-sensor version (XIAO nRF52840 Sense nodes).", ""]

    L += ["## Data summary", "",
          "| | ax (g) | ay (g) | az (g) | gx (deg/s) | gy (deg/s) | gz (deg/s) |", "|---|---|---|---|---|---|---|"]
    for name, fn in (("mean", np.mean), ("min", np.min), ("max", np.max)):
        acc_vals = [f"{fn(acc[:, i]):.3f}" for i in range(3)]
        gyr_vals = [f"{fn(gyr[:, i]):.1f}" for i in range(3)]
        L.append(f"| {name} | " + " | ".join(acc_vals + gyr_vals) + " |")
    L += ["", "When the sensor is still, acceleration should total about 1 g (gravity) and rotation should be close to 0.",
          "", "![signals](fig_signals.png)", "", "![spacing](fig_intervals.png)", ""]
    (folder / "report.md").write_text("\n".join(L))


# Main function

def main():
    """
    Find the Arduino, record, analyse, save, print the results.

    Parameters:
        none (settings come from the command line, see the top of this file)
    Returns:
        nothing
    """
    p = argparse.ArgumentParser(description="Live IMU data from the Arduino, saved and checked.")
    p.add_argument("--port", default=None, help="Arduino port, only needed if it isn't found automatically")
    p.add_argument("--seconds", type=float, default=None, help="stop automatically after this many seconds")
    p.add_argument("--no-plot", action="store_true", help="no live plot")
    p.add_argument("--notes", default="", help="setup notes saved in the report")
    args = p.parse_args()

    port = args.port or find_arduino_port()
    rows, frames = record(port, args.seconds, not args.no_plot)
    if len(rows) < 10:
        raise SystemExit("Too little data was recorded to analyse.")

    folder = Path("runs") / datetime.now().strftime("%Y-%m-%d_%H%M%S") # one folder per run
    folder.mkdir(parents=True)
    m, t_uno, dt = analyze(rows, frames)
    table = results(m)
    save_csv(rows, t_uno, folder / "samples.csv")
    save_figures(rows, t_uno, dt, folder)
    save_report(m, table, rows, folder, args.notes)

    print("\nResults")
    for requirement, measured, needs, result in table:
        print(f"  {result:<5} {requirement:<36} {measured:>9}   needs {needs}")
    print(f"\nSaved to {folder}/  (open report.md in VS Code, Ctrl+Shift+V to view)")


if __name__ == "__main__":
    main()