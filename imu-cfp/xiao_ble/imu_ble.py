"""
imu_ble.py - wireless live data script

Connects to the XIAO nodes over Bluetooth (xiao_ble.ino), shows their data
live, saves it to CSV, and checks it against our requirements when you stop.

How to run (nodes powered on):
    python imu_ble.py
That connects to IMU-1 and IMU-2. To choose the sensors:
    python imu_ble.py --sensors IMU-1
Tap test for timing between sensors (R8), both sensors fixed to one rigid object:
    python imu_ble.py --taps

Stop with Ctrl+C or by closing the plot window. The recording also stops by itself
when every sensor has disconnected (e.g. its battery ran out); it is still saved and
checked. A sensor that disconnects, goes quiet while connected, or sends stuck values
fails the "Sensor health" row of the report.

The data is written to runs/<date>_<time>/ while recording (every 0.1 s), so nothing is lost if
the script stops early, and metrics.py can follow it live in a second terminal:
    python metrics.py --live
    
Wheelchair metrics in report.md at the end, when both the frame and wheel sensor are connected:
    --frame IMU-1 --wheel IMU-2 -> which sensor is on the frame and which on the wheel hub (these are the defaults)
    --wheel-radius 0.30 -> rear wheel radius in m
    --frame-forward +x -> the frame sensor's axis that points to the front of the chair
    --wheel-flip -> use if the speed shows negative when rolling forward
    --no-metrics -> turn them off
Keep the chair still on level ground for the first 2 s (calibration).

The raw data is saved unprocessed (counts, g and deg/s). Pushes, slope, elevation and
surface are worked out from it alongside, by metrics.py. (The accelerometer's own
~23 Hz low-pass filter is on, see xiao_ble.ino.)
"""
import argparse
import asyncio
import csv
import os
import struct
import time
from datetime import datetime
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from bleak import BleakClient, BleakScanner

import metrics # wheelchair metrics: pushes, speed, slope, elevation, surface

# BLE settings: these must match xiao_ble.ino
DATA_UUID = "4f2a0002-8c1e-4b7a-9d3e-6a1b2c3d4e5f" # IMU samples
BATTERY_UUID = "4f2a0003-8c1e-4b7a-9d3e-6a1b2c3d4e5f" # battery voltage (mV)
SCAN_TIMEOUT_S = 15 # seconds to look for each sensor

# Sensor settings: these must match xiao_ble.ino
ACCEL_COUNTS_PER_G = 1000 / 0.488 # raw counts per 1 g at the ±16 g range (2049.2)
GYRO_COUNTS_PER_DPS = 1000 / 70 # raw counts per 1 deg/s at the ±2000 deg/s range (14.29)
SAMPLES_PER_PACKET = 5 # samples per BLE message (only used in the report text)

# Requirements from the DHF1, with some newly proposed ones (for DHF2)
TARGET_HZ = 100 # R5: at least 100 samples per second
RATE_TOLERANCE_HZ = 0.5 # R5 passes from 99.5 Hz, to allow for normal clock error
REGULARITY_MIN_PCT = 95 # proposed: % of sample gaps that must be within ±1 ms of 10 ms
LOST_MAX_PCT = 1.0 # proposed: at most 1% of samples may go missing
SCREEN_DELAY_MAX_MS = 1000 # R10: data on screen within 1 s (95% of the time)
SYNC_MAX_MS = 10 # R8: the same knock seen by two sensors within 10 ms

# Sensor health checks
STALL_S = 1.0 # a connected sensor that sends nothing for this long has stalled (e.g. node froze)
FROZEN_MAX_S = 0.5 # all six values exactly unchanged for this long = stuck data (a live IMU always has noise)

# Tap test settings (R8)
TAP_THRESHOLD_G = 2.0 # a knock = total acceleration above 2 g (still = 1 g)
TAP_MIN_SPACING_S = 0.5 # crossings closer than this count as one knock
TAP_MATCH_WINDOW_S = 0.2 # knocks further apart than this are not the same knock

# Live plot settings
PLOT_WINDOW_S = 5 # the live plot shows the last 5 seconds
PLOT_EVERY_S = 0.1 # redraw the plot 10 times per second
WRITE_EVERY_S = 0.1 # write new samples to the CSVs 10 times per second (metrics.py --live reads them)
COLORS = ["#2a78d6", "#eb6834", "#1baf7a"] # line colours for x, y, z (or sensor 1, 2, 3)

# Helper functions

def parse_packet(data):
    """
    Turns one BLE message from a node into samples.

    Parameters:
        data (bytes): one message (format at the top of xiao_ble.ino)
    Returns:
        list of samples, each [t_us, n, ax, ay, az, gx, gy, gz], or [] if the
        message has the wrong length
    """
    if len(data) < 20 or (len(data) - 4) % 16 != 0:
        return []
    first_n = struct.unpack_from("<I", data, 0)[0]
    samples = []
    for i in range((len(data) - 4) // 16):
        t_us, ax, ay, az, gx, gy, gz = struct.unpack_from("<I6h", data, 4 + 16 * i)
        samples.append([t_us, first_n + i, ax, ay, az, gx, gy, gz])
    return samples


def new_stream(name):
    """
    Makes the empty record for one sensor.

    Parameters:
        name (str): the node's BLE name, e.g. "IMU-1"
    Returns:
        dict with
            rows: samples, each [laptop_time_s, t_us, n, ax, ay, az, gx, gy, gz]
            frames: plot redraws, each [laptop time drawn, t_us of newest sample shown]
            battery: [laptop_time_s, volts] pairs
            offset, node_s: used to line up the live plot with the laptop clock
            disconnects: laptop times the connection dropped by itself
            stopping: True once the script is disconnecting on purpose (so that doesn't count as a drop)
            last_arrival: laptop time the latest message arrived (None before the first)
            stalls: laptop times the sensor went quiet for STALL_S while still connected
            stalled: True while it is quiet right now
    """
    return {"name": name, "rows": [], "frames": [], "battery": [], "offset": None,
            "node_s": None, "disconnects": [], "stopping": False,
            "last_arrival": None, "stalls": [], "stalled": False}


def make_handlers(stream, t0):
    """
    Makes the functions that run when a node sends data or battery voltage.

    Parameters:
        stream (dict): the sensor's record from new_stream()
        t0 (float): laptop clock (time.perf_counter) at the start of recording
    Returns:
        on_data, on_battery (functions)
    """
    def on_data(_, data):
        arrival = time.perf_counter() - t0
        stream["last_arrival"] = arrival
        for s in parse_packet(data):
            stream["rows"].append([arrival] + s)
            # Node time in seconds (keeps counting when the node clock goes back to 0)
            if stream["node_s"] is None:
                stream["node_s"] = s[0] / 1e6
            else:
                step = (s[0] - stream["rows"][-2][1]) % 2 ** 32
                stream["node_s"] += step / 1e6
            # Live plot clock offset: smallest (arrival - node time) so far
            lag = arrival - stream["node_s"]
            if stream["offset"] is None or lag < stream["offset"]:
                stream["offset"] = lag

    def on_battery(_, data):
        if len(data) == 2:
            mv = struct.unpack("<H", data)[0]
            stream["battery"].append([time.perf_counter() - t0, mv / 1000])

    return on_data, on_battery


CSV_HEADER = ["laptop_arrival_s", "aligned_time_s", "node_time_s", "sample_num",
              "ax_raw", "ay_raw", "az_raw", "gx_raw", "gy_raw", "gz_raw",
              "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps"]


def csv_row(r, t_node, t_aligned):
    """
    Formats one sample as a CSV row: raw counts plus values in g and deg/s.

    Parameters:
        r (list): one sample [laptop_time_s, t_us, n, ax, ay, az, gx, gy, gz]
        t_node (float): node time of the sample (s, from the first sample)
        t_aligned (float): the sample's time on the laptop clock (s)
    Returns:
        list of values for csv.writer
    """
    acc = [v / ACCEL_COUNTS_PER_G for v in r[3:6]]
    gyr = [v / GYRO_COUNTS_PER_DPS for v in r[6:9]]
    # 4 decimals for g and 2 for deg/s match the sensor's resolution (~0.0005 g, ~0.07 deg/s)
    return [f"{r[0]:.4f}", f"{t_aligned:.6f}", f"{t_node:.6f}", r[2], *r[3:9],
            *[f"{v:.4f}" for v in acc], *[f"{v:.2f}" for v in gyr]]


def open_live_files(streams, folder):
    """
    Creates samples_<name>.csv and battery_<name>.csv for every sensor, to be filled while recording.

    Parameters:
        streams (list of dicts): the sensors' records
        folder (Path): the run folder
    Returns:
        dict: for each sensor name, its open files, writers and how much has been written so far
    """
    files = {}
    for s in streams:
        f = open(folder / f"samples_{s['name']}.csv", "w", newline="")
        fb = open(folder / f"battery_{s['name']}.csv", "w", newline="")
        w, wb = csv.writer(f), csv.writer(fb)
        w.writerow(CSV_HEADER)
        wb.writerow(["laptop_time_s", "battery_v"])
        files[s["name"]] = {"f": f, "w": w, "fb": fb, "wb": wb, "rows": 0, "battery": 0,
                            "first_us": None, "last_us": None, "node_s": 0.0}
    return files


def write_live_files(streams, files):
    """
    Appends the samples and battery readings that arrived since the last call, then
    flushes them so another program (metrics.py --live) can read them straight away.

    Parameters:
        streams (list of dicts): the sensors' records
        files (dict): from open_live_files()
    Returns:
        nothing
    """
    for s in streams:
        lf = files[s["name"]]
        offset = s["offset"] or 0.0 # live estimate of the node-to-laptop clock offset (replaced at the end)
        for r in s["rows"][lf["rows"]:]:
            if lf["first_us"] is None:
                lf["first_us"] = lf["last_us"] = r[1]
            lf["node_s"] += ((r[1] - lf["last_us"]) % 2 ** 32) / 1e6 # node time, also across the clock restart
            lf["last_us"] = r[1]
            first_s = lf["first_us"] / 1e6
            lf["w"].writerow(csv_row(r, lf["node_s"], first_s + lf["node_s"] + offset))
        lf["rows"] = len(s["rows"])
        for t, v in s["battery"][lf["battery"]:]:
            lf["wb"].writerow([f"{t:.2f}", f"{v:.3f}"])
        lf["battery"] = len(s["battery"])
        lf["f"].flush()
        lf["fb"].flush()


def close_live_files(files):
    """
    Closes the files from open_live_files().

    Parameters:
        files (dict): from open_live_files()
    Returns:
        nothing
    """
    for lf in files.values():
        lf["f"].close()
        lf["fb"].close()


async def connect(stream, t0):
    """
    Finds a node by name, connects, and starts receiving data.

    Parameters:
        stream (dict): the sensor's record from new_stream()
        t0 (float): laptop clock at the start of recording
    Returns:
        BleakClient: the connection. Stops the script if the node isn't found or won't connect.
    """
    name = stream["name"]
    print(f"Looking for {name}...")
    try:
        device = await BleakScanner.find_device_by_name(name, timeout=SCAN_TIMEOUT_S)
    except Exception as e: # e.g. Bluetooth is off, or the laptop hasn't allowed it
        raise SystemExit(f"Couldn't search for {name} ({e}). Is Bluetooth on, and allowed for VS Code / Terminal?")
    if device is None:
        raise SystemExit(f"Couldn't find {name}. Check it is on, not connected to anything "
                         f"else, and that NODE_NAME is {name} in xiao_ble.ino.")

    def on_disconnect(_):
        if stream["stopping"]: # the script disconnected on purpose at the end
            return
        stream["disconnects"].append(time.perf_counter() - t0)
        print(f"\n!! {name} disconnected (out of range, battery empty or switched off)")

    client = BleakClient(device, disconnected_callback=on_disconnect)
    on_data, on_battery = make_handlers(stream, t0)
    try:
        await client.connect()
        await client.start_notify(DATA_UUID, on_data)
        await client.start_notify(BATTERY_UUID, on_battery)
    except Exception as e: # e.g. the node went out of range while connecting
        raise SystemExit(f"Found {name} but couldn't connect ({e}). Power-cycle it and try again.")
    print(f"Connected to {name} (message size {client.mtu_size} bytes)")
    return client


def setup_plot(names):
    """
    Opens the live plot: one column per sensor, acceleration on top, angular velocity below.

    Parameters:
        names (list of str): sensor names
    Returns:
        fig (matplotlib Figure): the window
        lines (dict): for each name, (acceleration lines, angular velocity lines) for x, y, z
    """
    plt.ion() # interactive mode: the window updates while the script runs
    fig, axes = plt.subplots(2, len(names), figsize=(6 * len(names), 6), sharex=True, squeeze=False)
    lines = {}
    for col, name in enumerate(names):
        ax_a, ax_g = axes[0, col], axes[1, col]
        lines_a = [ax_a.plot([], [], color=c, lw=1.5, label=k)[0] for c, k in zip(COLORS, "xyz")]
        lines_g = [ax_g.plot([], [], color=c, lw=1.5, label=k)[0] for c, k in zip(COLORS, "xyz")]
        lines[name] = (lines_a, lines_g)
        ax_a.set_ylim(-3, 3) # fixed axes so the plot doesn't jump around
        ax_g.set_ylim(-600, 600)
        ax_g.set_xlim(-PLOT_WINDOW_S, 0)
        ax_g.set_xlabel("seconds before now")
        ax_a.set_title(f"{name}  |  waiting for data", loc="left")
        for ax in (ax_a, ax_g):
            ax.grid(True, alpha=0.3)
            ax.legend(loc="upper left", ncol=3)
    axes[0, 0].set_ylabel("acceleration (g)")
    axes[1, 0].set_ylabel("angular velocity (deg/s)")
    fig.tight_layout()
    plt.show(block=False)
    return fig, lines


def update_plot(fig, lines, streams, t0):
    """
    Redraws the live plot with the last PLOT_WINDOW_S seconds of each sensor
    and logs each frame (for R10).

    Parameters:
        fig (matplotlib Figure): the window from setup_plot()
        lines (dict): the lines from setup_plot()
        streams (list of dicts): the sensors' records
        t0 (float): laptop clock at the start of recording
    Returns:
        nothing
    """
    now = time.perf_counter() - t0
    for col, s in enumerate(streams):
        rows = s["rows"]
        if not rows:
            continue
        recent = np.array(rows[-PLOT_WINDOW_S * TARGET_HZ:], dtype=float)
        # Put node time on the laptop clock so the sensors line up
        back = ((recent[-1, 1] - recent[:, 1]) % 2 ** 32) / 1e6 # seconds before the newest sample
        x = s["node_s"] - back + s["offset"] - now
        lines_a, lines_g = lines[s["name"]]
        for i in range(3):
            lines_a[i].set_data(x, recent[:, 3 + i] / ACCEL_COUNTS_PER_G)
            lines_g[i].set_data(x, recent[:, 6 + i] / GYRO_COUNTS_PER_DPS)
        n_rate = min(len(rows), TARGET_HZ) # the last ~1 s of samples
        span_s = ((rows[-1][1] - rows[-n_rate][1]) % 2 ** 32) / 1e6 # time they covered, by the node's clock
        rate = (n_rate - 1) / span_s if span_s > 0 else 0
        missed = (rows[-1][2] - rows[0][2] + 1) - len(rows)
        battery = f"  |  {s['battery'][-1][1]:.2f} V" if s["battery"] else ""
        fig.axes[col].set_title(f"{s['name']}  |  {rate:.0f} Hz  |  missed {missed}{battery}", loc="left")
    fig.canvas.draw_idle()
    plt.pause(0.001) # gives the window a moment to actually redraw
    drawn = time.perf_counter() - t0
    for s in streams:
        # Only a redraw that shows a new sample counts for R10. Redrawing a quiet or
        # dropped sensor's old sample says nothing about how fast the screen is.
        if s["rows"] and (not s["frames"] or s["frames"][-1][1] != s["rows"][-1][1]):
            s["frames"].append([drawn, s["rows"][-1][1]])


async def record(streams, t0, folder):
    """
    Connects to every sensor and records until stopped, showing the data live.
    Stops on Ctrl+C, when the plot window is closed, or when every sensor has disconnected.

    Parameters:
        streams (list of dicts): from new_stream(), filled in as data arrives
        t0 (float): laptop clock at the start of recording
        folder (Path): run folder; the CSVs are written there every 0.1 s while recording
    Returns:
        str: why the recording stopped, "user" or "all_disconnected"
    """
    clients = []
    files = None
    stop = "user"
    try:
        for s in streams: # one at a time, more reliable than scanning for both at once
            clients.append(await connect(s, t0))
        for s in streams: # drop data that arrived while the others were connecting
            s["rows"].clear()
            s["offset"] = s["node_s"] = None
        files = open_live_files(streams, folder)
        print(f"Recording to {folder}/. Press Ctrl+C or close the plot to stop.")
        print("For live wheelchair metrics, run in a second terminal:  python metrics.py --live\n")

        fig, lines = setup_plot([s["name"] for s in streams])
        start = time.perf_counter() - t0
        last_draw = last_print = last_write = 0.0
        while True:
            await asyncio.sleep(0.01) # lets incoming messages be processed
            now = time.perf_counter() - t0
            if all(s["disconnects"] for s in streams): # nothing left to record from
                print("\nEvery sensor has disconnected. Stopping and saving what was recorded.")
                stop = "all_disconnected"
                break
            for s in streams: # still connected but nothing arriving = the node has stalled
                quiet = now - max(s["last_arrival"] or 0.0, start)
                if not s["disconnects"] and quiet > STALL_S and not s["stalled"]:
                    s["stalled"] = True
                    s["stalls"].append(now - quiet)
                    print(f"\n!! {s['name']} is still connected but has sent nothing for {STALL_S:.0f} s")
                elif quiet <= STALL_S:
                    s["stalled"] = False
            if now - last_write >= WRITE_EVERY_S: # save what arrived so far
                write_live_files(streams, files)
                last_write = now
            if now - last_draw >= PLOT_EVERY_S:
                if not plt.get_fignums(): # no plot window open, therefore it was closed
                    break
                update_plot(fig, lines, streams, t0)
                last_draw = now
            if now - last_print >= 1: # one status line per second in the terminal
                parts = []
                for s in streams:
                    rows = s["rows"]
                    arrived = sum(1 for r in rows[-2 * TARGET_HZ:] if r[0] >= now - 1)
                    missed = (rows[-1][2] - rows[0][2] + 1) - len(rows) if rows else 0
                    parts.append(f"{s['name']}: {arrived:3d} Hz, missed {missed}")
                print(f"{now - start:6.1f} s   " + "   ".join(parts))
                last_print = now
    except asyncio.CancelledError: # Ctrl+C
        pass
    finally:
        if files:
            write_live_files(streams, files) # the last few samples
            close_live_files(files)
        for s in streams:
            s["stopping"] = True # our own disconnects below are not drops
        for c in clients:
            try:
                await c.disconnect()
            except Exception: # already disconnected
                pass
        plt.close("all")
    return stop


def analyze(rows, frames):
    """
    Works out the numbers checked against the requirements, for one sensor.

    Parameters:
        rows (list of lists): the sensor's samples
        frames (list of lists): the sensor's plot redraws
    Returns:
        m (dict): the results, with keys
            samples, duration_s, frozen_s, rate_hz, median_gap_ms, regular_pct, longest_gap_ms,
            lost, lost_pct, latency_ms (median, 95th percentile), screen_delay_ms
            (median, 95th percentile) or None
        t_node (numpy array): node time of each sample in seconds, starting at 0
        dt (numpy array): time between consecutive samples in seconds
        t_aligned (numpy array): each sample's time on the laptop clock (s)
    """
    data = np.array(rows, dtype=float)
    arrival = data[:, 0] # laptop time each sample arrived
    n = data[:, 2] # sample numbers

    # Node time in seconds. The node clock goes back to 0 after ~71.6 minutes, so add 2^32 if it does.
    steps = np.diff(data[:, 1])
    steps[steps < 0] += 2 ** 32
    t_node = np.concatenate([[0], np.cumsum(steps)]) / 1e6
    dt = np.diff(t_node)

    m = {"samples": len(data), "duration_s": t_node[-1]}

    # R5: rate timed with the laptop's clock, so the node's clock is checked independently.
    # Skip the first second while the connection settles.
    k = np.searchsorted(arrival, min(1.0, arrival[-1] / 2))
    m["rate_hz"] = (n[-1] - n[k]) / (arrival[-1] - arrival[k])

    # Stuck data: the longest stretch where all six values stayed exactly the same.
    # A working IMU always has a little noise, so this should be a sample or two at most.
    same = np.all(np.diff(data[:, 3:9], axis=0) == 0, axis=1)
    longest = run = 0
    for s in same:
        run = run + 1 if s else 0
        longest = max(longest, run)
    m["frozen_s"] = longest / TARGET_HZ

    m["median_gap_ms"] = np.median(dt) * 1000
    m["regular_pct"] = 100 * np.mean(np.abs(dt - 1 / TARGET_HZ) <= 0.001) # gaps within 9-11 ms
    m["longest_gap_ms"] = dt.max() * 1000

    # Missed samples = sample numbers that never arrived (lost over BLE or skipped on the node)
    expected = n[-1] - n[0] + 1
    m["lost"] = int(expected - len(n))
    m["lost_pct"] = 100 * m["lost"] / expected

    # Line up the node and laptop clocks using the fastest-arriving samples (as in imu_cfp.py).
    # A straight-line fit handles the two clocks running at slightly different speeds.
    delay = arrival - t_node # arrival time minus read time, plus an unknown clock offset
    chunks = np.array_split(np.arange(len(delay)), 10)
    xs = [t_node[c][np.argmin(delay[c])] for c in chunks]
    ys = [delay[c].min() for c in chunks]
    slope, offset = np.polyfit(xs, ys, 1)
    t_aligned = t_node + offset + slope * t_node

    # Transport latency: read on the node -> arrived on the laptop
    lat = (arrival - t_aligned) * 1000
    m["latency_ms"] = (np.median(lat), np.percentile(lat, 95))

    # R10 screen delay: from when a sample was read to when it was drawn
    m["screen_delay_ms"] = None
    if frames:
        f = np.array(frames, dtype=float)
        newest = ((f[:, 1] - data[0, 1]) % 2 ** 32) / 1e6 # node time (s) of the newest sample in each frame
        screen = (f[:, 0] - (newest + offset + slope * newest)) * 1000
        m["screen_delay_ms"] = (np.median(screen), np.percentile(screen, 95))

    return m, t_node, dt, t_aligned


def find_taps(t_aligned, rows):
    """
    Finds the moments a sensor was knocked: total acceleration rising above TAP_THRESHOLD_G.

    Parameters:
        t_aligned (numpy array): the sensor's sample times on the laptop clock (s)
        rows (list of lists): the sensor's samples
    Returns:
        numpy array of knock times (s, laptop clock)
    """
    acc = np.array(rows, dtype=float)[:, 3:6] / ACCEL_COUNTS_PER_G
    above = np.linalg.norm(acc, axis=1) > TAP_THRESHOLD_G
    taps = []
    for i in np.flatnonzero(above[1:] & ~above[:-1]) + 1: # first sample of each crossing
        if not taps or t_aligned[i] - taps[-1] >= TAP_MIN_SPACING_S:
            taps.append(t_aligned[i])
    return np.array(taps)


def tap_offsets(taps_a, taps_b):
    """
    Pairs up the knocks two sensors saw and measures how far apart in time they are.

    Parameters:
        taps_a, taps_b (numpy arrays): knock times of the two sensors (s, laptop clock)
    Returns:
        numpy array of offsets in ms (sensor b minus sensor a), one per matched knock
    """
    offsets = []
    for t in taps_a:
        if len(taps_b) == 0:
            break
        nearest = taps_b[np.argmin(np.abs(taps_b - t))]
        if abs(nearest - t) <= TAP_MATCH_WINDOW_S:
            offsets.append((nearest - t) * 1000)
    return np.array(offsets)


def verdict(passed):
    """
    Turns a check into the word used in the tables.

    Parameters:
        passed (bool or None): the check's outcome, None if not tested
    Returns:
        str: "PASS", "FAIL" or "n/a"
    """
    if passed is None:
        return "n/a"
    return "PASS" if passed else "FAIL"


def results(ms, sync, csv_ok, problems):
    """
    Compares the measured numbers with the requirements, for every sensor.

    Parameters:
        ms (dict): for each sensor name, its results from analyze()
        sync (dict or None): tap test results from main(), or None if not run
        csv_ok (dict): for each sensor name, True if its CSV has one full row per sample (check_csv())
        problems (list of str): sensor health problems found in main() (drop-outs, stalls,
            stuck data, too little data), empty if none
    Returns:
        list of tuples (requirement, [measured per sensor], needs, result). A row
        passes only if every sensor passes. Rows about all sensors together have
        one measured value.
    """
    names = list(ms)
    table = []

    def row(requirement, values, needs, oks):
        """Adds one per-sensor row. values/oks: one entry per sensor (ok None = not tested)."""
        if any(ok is None for ok in oks):
            passed = None
        else:
            passed = all(oks)
        table.append((requirement, values, needs, verdict(passed)))

    row("R5 Sampling rate", [f"{ms[k]['rate_hz']:.1f} Hz" for k in names], f"≥ {TARGET_HZ} Hz",
        [ms[k]["rate_hz"] >= TARGET_HZ - RATE_TOLERANCE_HZ for k in names])
    row("R5 Regularity (proposed)", [f"{ms[k]['regular_pct']:.1f}%" for k in names], f"≥ {REGULARITY_MIN_PCT}%",
        [ms[k]["regular_pct"] >= REGULARITY_MIN_PCT for k in names])
    row("Missed samples (proposed)", [f"{ms[k]['lost_pct']:.2f}%" for k in names], f"≤ {LOST_MAX_PCT}%",
        [ms[k]["lost_pct"] <= LOST_MAX_PCT for k in names])
    row("R10 Screen delay (95%)",
        [f"{ms[k]['screen_delay_ms'][1]:.0f} ms" if ms[k]["screen_delay_ms"] else "-" for k in names],
        f"≤ {SCREEN_DELAY_MAX_MS} ms",
        [ms[k]["screen_delay_ms"][1] <= SCREEN_DELAY_MAX_MS if ms[k]["screen_delay_ms"] else None for k in names])
    row("R11 Wireless transfer", ["yes" if ms[k]["samples"] > 0 else "no" for k in names], "pass",
        [ms[k]["samples"] > 0 for k in names])
    row("R17 Raw data export", ["complete" if csv_ok[k] else "rows missing" for k in names],
        "1 full CSV row per sample", [csv_ok[k] for k in names])
    # One row for all sensors: each stayed connected, kept sending, and its data wasn't stuck
    table.append(("Sensor health (whole run)", ["; ".join(problems) or "no problems"],
                  "no problems", verdict(not problems)))

    if sync and len(sync["offsets"]):
        worst = np.max(np.abs(sync["offsets"]))
        table.append((f"R8 Timing between sensors ({sync['pair']}, worst of {len(sync['offsets'])} knocks)",
                      [f"{worst:.0f} ms"], f"≤ {SYNC_MAX_MS} ms", verdict(worst <= SYNC_MAX_MS)))
    else:
        table.append(("R8 Timing between sensors (tap test)", ["-"], f"≤ {SYNC_MAX_MS} ms", "n/a"))
    return table


def save_csv(stream, t_node, t_aligned, path):
    """
    Saves one sensor's final CSV, sorted by sample number and with the better clock
    alignment from analyze(). It replaces the file written live, in one step, so a
    program reading the live file never sees half a file.

    Parameters:
        stream (dict): the sensor's record
        t_node (numpy array): node time of each sample (s), from analyze()
        t_aligned (numpy array): laptop-clock time of each sample (s), from analyze()
        path (Path): where to save the file
    Returns:
        nothing
    """
    tmp = path.with_suffix(".tmp")
    with open(tmp, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(CSV_HEADER)
        for r, tn, ta in zip(stream["rows"], t_node, t_aligned):
            w.writerow(csv_row(r, tn, ta))
    os.replace(tmp, path)


def check_csv(path, n_samples):
    """
    Reads a saved samples_<name>.csv back from disk and checks it (R17): one row
    per recorded sample, and every row has all its values filled in.

    Parameters:
        path (Path): the CSV written by save_csv()
        n_samples (int): how many samples that sensor recorded
    Returns:
        bool: True if the file is complete, False otherwise
    """
    with open(path, newline="") as f:
        lines = list(csv.reader(f))[1:] # skip the header row
    every_row_full = all(len(r) == len(CSV_HEADER) and all(v != "" for v in r) for r in lines)
    return len(lines) == n_samples and every_row_full


def save_figures(streams, out, folder, sync):
    """
    Saves the figures for the slides: 10 s of recorded motion from every sensor on
    one timeline, how evenly spaced the samples were, and (with --taps) one knock
    as both sensors saw it.

    Parameters:
        streams (list of dicts): the sensors' records
        out (dict): for each sensor name, (m, t_node, dt, t_aligned) from analyze()
        folder (Path): the run folder to save into
        sync (dict or None): tap test results, or None
    Returns:
        nothing (writes fig_signals.png, fig_intervals.png and maybe fig_tap.png)
    """
    # Figure 1: 10 s from the middle of the recording, shared time axis
    t_all = np.concatenate([out[s["name"]][3] for s in streams])
    mid = (t_all.min() + t_all.max()) / 2
    fig, axes = plt.subplots(2, len(streams), figsize=(5 * len(streams), 5), sharex=True, squeeze=False)
    for col, s in enumerate(streams):
        t = out[s["name"]][3]
        data = np.array(s["rows"], dtype=float)
        keep = (t >= mid - 5) & (t <= mid + 5)
        for i in range(3):
            axes[0, col].plot(t[keep] - mid, data[keep, 3 + i] / ACCEL_COUNTS_PER_G, color=COLORS[i], lw=1.2, label="xyz"[i])
            axes[1, col].plot(t[keep] - mid, data[keep, 6 + i] / GYRO_COUNTS_PER_DPS, color=COLORS[i], lw=1.2, label="xyz"[i])
        axes[0, col].set_title(s["name"], loc="left")
        axes[1, col].set_xlabel("time (s, shared clock)")
        for ax in axes[:, col]:
            ax.grid(True, alpha=0.3)
            ax.legend(loc="upper right", ncol=3)
    axes[0, 0].set_ylabel("acceleration (g)")
    axes[1, 0].set_ylabel("angular velocity (deg/s)")
    fig.suptitle("Recorded IMU data over BLE (10 s from the middle)", x=0.01, ha="left")
    fig.tight_layout()
    fig.savefig(folder / "fig_signals.png", dpi=200)
    plt.close(fig)

    # Figure 2: gaps between samples, one outline per sensor (a single tall bar at 10 ms = perfectly regular)
    fig, ax = plt.subplots(figsize=(6, 3))
    for i, s in enumerate(streams):
        dt = out[s["name"]][2]
        ax.hist(np.clip(dt * 1000, 0, 30), bins=60, range=(0, 30), histtype="step", lw=2,
                color=COLORS[i % 3], label=s["name"])
    ax.axvline(10, color="gray", linestyle="--") # the 10 ms target
    ax.set_yscale("log") # log scale so rare long gaps are still visible
    ax.set_xlabel("time between samples (ms)")
    ax.set_ylabel("count (log scale)")
    ax.set_title("Sample spacing (target 10 ms)", loc="left")
    ax.legend()
    fig.tight_layout()
    fig.savefig(folder / "fig_intervals.png", dpi=200)
    plt.close(fig)

    # Figure 3: the first matched knock, as each sensor saw it
    if sync and len(sync["offsets"]):
        t_tap = sync["first_tap"]
        fig, ax = plt.subplots(figsize=(6, 3))
        for i, s in enumerate(streams):
            t = out[s["name"]][3]
            acc = np.array(s["rows"], dtype=float)[:, 3:6] / ACCEL_COUNTS_PER_G
            keep = np.abs(t - t_tap) <= 0.15
            ax.plot((t[keep] - t_tap) * 1000, np.linalg.norm(acc[keep], axis=1), marker="o", ms=4,
                    lw=2, color=COLORS[i % 3], label=s["name"])
        ax.axhline(TAP_THRESHOLD_G, color="gray", linestyle="--")
        ax.set_xlabel("time around the knock (ms)")
        ax.set_ylabel("total acceleration (g)")
        ax.set_title("One knock seen by both sensors", loc="left")
        ax.grid(True, alpha=0.3)
        ax.legend()
        fig.tight_layout()
        fig.savefig(folder / "fig_tap.png", dpi=200)
        plt.close(fig)


def save_report(streams, out, table, sync, folder, stop, metric_lines=None):
    """
    Writes report.md: the pass/fail table, what each result means, a data
    summary per sensor and the figures.

    Parameters:
        streams (list of dicts): the sensors' records
        out (dict): for each sensor name, (m, t_node, dt, t_aligned) from analyze()
        table (list of tuples): pass/fail table from results()
        sync (dict or None): tap test results, or None
        folder (Path): the run folder to save into
        stop (str): why the recording stopped, from record()
        metric_lines (list of str or None): wheelchair metrics section from metrics.py, if calculated
    Returns:
        nothing (writes report.md)
    """
    names = [s["name"] for s in streams]
    ms = {k: out[k][0] for k in names}
    ended = {"user": "was stopped by hand (Ctrl+C or closing the plot)",
             "all_disconnected": "stopped by itself because every sensor had disconnected"}

    L = [f"# CFP results (wireless): {folder.name}", ""] # L = the report's lines
    L += [f"{len(names)} XIAO nRF52840 Sense node(s) ({', '.join(names)}) streaming at the same time over "
          f"Bluetooth Low Energy to a laptop. "
          + " ".join(f"{k}: {ms[k]['samples']} samples over {ms[k]['duration_s']:.1f} s." for k in names)
          + f" The recording {ended[stop]}.", "",
          "| Requirement | " + " | ".join(names) + " | Needs | Result |",
          "|---|" + "---|" * len(names) + "---|---|"]
    for requirement, values, needs, result in table:
        if len(values) == 1 and len(names) > 1: # a row about all sensors together
            values = [values[0]] + [""] * (len(names) - 1)
        L.append(f"| {requirement} | " + " | ".join(values) + f" | {needs} | {result} |")

    def each(fmt, key):
        """Lists one result for every sensor, e.g. "IMU-1 100.0 Hz, IMU-2 99.9 Hz"."""
        return ", ".join(f"{k} {fmt(ms[k][key])}" for k in names)

    missed = ", ".join(f"{k} {ms[k]['lost']} ({ms[k]['lost_pct']:.2f}%)" for k in names)
    latency = ", ".join(f"{k} {ms[k]['latency_ms'][0]:.0f} / {ms[k]['latency_ms'][1]:.0f} ms" for k in names)
    L += ["", "## What the results mean", "",
          f"**Sampling rate (R5).** Samples per second that reached the laptop, timed with the laptop's own clock "
          f"so each node's clock is checked independently: {each(lambda v: f'{v:.1f} Hz', 'rate_hz')}.", "",
          f"**Regularity (R5, proposed).** Share of gaps between samples within ±1 ms of the 10 ms target: "
          f"{each(lambda v: f'{v:.1f}%', 'regular_pct')} (longest gap {each(lambda v: f'{v:.0f} ms', 'longest_gap_ms')}). "
          f"Even spacing matters because uneven samples distort speeds and frequencies calculated later.", "",
          f"**Missed samples (proposed).** Sample numbers that never arrived: {missed}. Over BLE this counts "
          f"messages lost on the radio as well as samples the node skipped. The client wants complete raw data, "
          f"so this should be close to zero.", "",
          f"**Transport latency.** Time from reading a sample to its arrival on the laptop, median / 95th "
          f"percentile: {latency}. It includes up to {(SAMPLES_PER_PACKET - 1) * 1000 // TARGET_HZ} ms of waiting "
          f"while a message of {SAMPLES_PER_PACKET} samples fills up.", ""]
    delays = [k for k in names if ms[k]["screen_delay_ms"]]
    if delays:
        L += ["**Screen delay (R10).** From the moment the newest sample in each frame was read to the moment that "
              "frame was drawn, median / 95th percentile: "
              + ", ".join(f"{k} {ms[k]['screen_delay_ms'][0]:.0f} / {ms[k]['screen_delay_ms'][1]:.0f} ms" for k in delays)
              + ". This includes the radio, waiting in a message and drawing. Older samples in the same frame waited "
              f"up to {PLOT_EVERY_S * 1000:.0f} ms longer for the redraw, and the monitor adds its own refresh time, "
              "so a slow-motion video of the sensor and screen together is the independent end-to-end check.", ""]
    L += ["**Raw data export (R17).** Each `samples_<name>.csv` was read back after saving and checked for one "
          "complete row per sample: laptop arrival time, aligned time, node time, sample number, raw counts and "
          "values in g and deg/s.", ""]
    L += ["**How the clocks are lined up.** Each node has its own clock. The script assumes the fastest-arriving "
          "samples took almost no time, and lines up the clocks from those. Over BLE even the fastest sample takes "
          "a few milliseconds, so latency and screen delay are underestimated by about that much. This is small "
          f"next to the {SCREEN_DELAY_MAX_MS} ms limit, but it is why R8 is measured with the tap test rather than "
          "trusted from the clock maths.", ""]
    if sync and len(sync["offsets"]):
        off = sync["offsets"]
        L += [f"**Timing between sensors (R8, tap test).** {len(off)} knocks were seen by both {sync['pair']}. "
              f"Offset (second minus first): median {np.median(off):+.1f} ms, worst {np.max(np.abs(off)):.1f} ms. "
              f"At 100 Hz each sensor only looks every 10 ms, so even with perfect clocks the two can see the same "
              f"knock up to 10 ms apart. A result near 10 ms is therefore at the limit of what this test can resolve.", ""]
    else:
        L += ["**Timing between sensors (R8).** Not tested in this run (run with `--taps` and knock both sensors "
              "together).", ""]
    if len(names) > 1:
        L += [f"**Several sensors (R9).** {len(names)} sensors streamed at the same time. Bluetooth bandwidth is "
              f"shared between connections, so the number R9 asks for has to be tested with that many nodes.", ""]
    disc = [f"{s['name']} at {t:.0f} s" for s in streams for t in s["disconnects"]]
    if disc:
        L += ["**Disconnections.** " + ", ".join(disc) + ". Data after a disconnection is missing from that sensor, "
              "and it is not counted under missed samples (those only cover the time it was connected), "
              "so the Sensor health row fails instead.", ""]
    stalls = [f"{s['name']} at {t:.0f} s" for s in streams for t in s["stalls"]]
    if stalls:
        L += ["**Stalls.** Still connected but nothing arriving for over "
              f"{STALL_S:.0f} s: " + ", ".join(stalls) + ". This usually means the node's program froze "
              "while its Bluetooth link stayed up.", ""]
    batt = [s for s in streams if s["battery"]]
    if batt:
        L += ["**Battery.** Voltage at start and end of the run: "
              + ", ".join(f"{s['name']} {s['battery'][0][1]:.2f} V → {s['battery'][-1][1]:.2f} V" for s in batt)
              + ". A full LiPo is about 4.2 V and nearly empty around 3.3 V. With USB plugged in and no battery "
                "this number is meaningless. Battery life (R16) needs its own long test.", ""]

    if metric_lines:
        L += metric_lines
    L += ["## Data summary", ""]
    for s in streams:
        data = np.array(s["rows"], dtype=float)
        acc = data[:, 3:6] / ACCEL_COUNTS_PER_G
        gyr = data[:, 6:9] / GYRO_COUNTS_PER_DPS
        L += [f"**{s['name']}**", "",
              "| | ax (g) | ay (g) | az (g) | gx (deg/s) | gy (deg/s) | gz (deg/s) |", "|---|---|---|---|---|---|---|"]
        for label, fn in (("mean", np.mean), ("min", np.min), ("max", np.max)):
            acc_vals = [f"{fn(acc[:, i]):.3f}" for i in range(3)]
            gyr_vals = [f"{fn(gyr[:, i]):.1f}" for i in range(3)]
            L.append(f"| {label} | " + " | ".join(acc_vals + gyr_vals) + " |")
        L.append("")
    L += ["When a sensor is still, acceleration should total about 1 g (gravity) and rotation should be close to 0.", "",
          "![signals](fig_signals.png)", "", "![spacing](fig_intervals.png)", ""]
    if sync and len(sync["offsets"]):
        L += ["![tap](fig_tap.png)", ""]
    (folder / "report.md").write_text("\n".join(L))


# Main function

def main():
    """
    Connect to the sensors, record, analyse, save, print the results.

    Parameters:
        none (settings come from the command line, see the top of this file)
    Returns:
        nothing
    """
    p = argparse.ArgumentParser(description="Live IMU data from XIAO nodes over BLE, saved and checked.")
    p.add_argument("--sensors", nargs="+", default=["IMU-1", "IMU-2"], help="BLE names of the nodes")
    p.add_argument("--taps", action="store_true", help="run the tap test for timing between sensors (R8)")
    p.add_argument("--frame", default="IMU-1", help="sensor on the wheelchair frame (for metrics)")
    p.add_argument("--wheel", default="IMU-2", help="sensor on the rear wheel hub (for metrics)")
    p.add_argument("--wheel-radius", type=float, default=metrics.WHEEL_RADIUS_M, help="rear wheel radius (m)")
    p.add_argument("--frame-forward", default="+x", help="frame sensor axis pointing forward, e.g. +x or -y")
    p.add_argument("--wheel-flip", action="store_true", help="use if speed is negative when rolling forward")
    p.add_argument("--no-metrics", action="store_true", help="don't calculate wheelchair metrics")
    args = p.parse_args()

    # Metrics need one sensor on the frame and one on the wheel. Off for the tap test (both on one bar).
    use_metrics = (not args.no_metrics and not args.taps and args.frame != args.wheel
                   and args.frame in args.sensors and args.wheel in args.sensors)
    settings = {"wheel_radius_m": args.wheel_radius, "frame_forward": args.frame_forward,
                "wheel_flip": args.wheel_flip}
    if use_metrics:
        print(f"Metrics: {args.frame} = frame, {args.wheel} = wheel. Keep the chair still for the first "
              f"{metrics.STILL_S:.0f} s.")

    folder = Path("runs") / datetime.now().strftime("%Y-%m-%d_%H%M%S") # one folder per run
    folder.mkdir(parents=True)
    streams = [new_stream(name) for name in args.sensors]
    t0 = time.perf_counter() # laptop clock: high resolution and never jumps
    stop = "user"
    try:
        stop = asyncio.run(record(streams, t0, folder))
    except KeyboardInterrupt: # Ctrl+C: the data recorded so far is kept
        pass
    except SystemExit: # a sensor wasn't found or wouldn't connect: nothing was recorded
        if not any(folder.iterdir()):
            folder.rmdir() # don't leave an empty run folder behind
        raise

    # Sensor health problems: dropped out, went quiet while connected, or sent (almost) nothing
    problems = [f"{s['name']} disconnected at {s['disconnects'][0]:.0f} s" for s in streams if s["disconnects"]]
    problems += [f"{s['name']} stopped sending at {s['stalls'][0]:.0f} s while connected" for s in streams if s["stalls"]]
    problems += [f"{s['name']} sent only {len(s['rows'])} samples" for s in streams if len(s["rows"]) < 10]
    streams = [s for s in streams if len(s["rows"]) >= 10]
    if not streams:
        (folder / "report.md").write_text("Too little data was recorded to analyse.\n") # tells metrics.py --live to stop
        raise SystemExit("Too little data was recorded to analyse.")
    for s in streams:
        s["rows"].sort(key=lambda r: r[2]) # sample-number order (BLE keeps order, this is just a safety net)

    out = {s["name"]: analyze(s["rows"], s["frames"]) for s in streams}
    problems += [f"{k} values stuck for {v[0]['frozen_s']:.1f} s" for k, v in out.items()
                 if v[0]["frozen_s"] >= FROZEN_MAX_S]

    sync = None
    if args.taps and len(streams) >= 2:
        a, b = streams[0], streams[1]
        taps_a = find_taps(out[a["name"]][3], a["rows"])
        taps_b = find_taps(out[b["name"]][3], b["rows"])
        offsets = tap_offsets(taps_a, taps_b)
        sync = {"pair": f"{a['name']} and {b['name']}", "offsets": offsets,
                "first_tap": taps_a[0] if len(taps_a) else None}
        print(f"Tap test: {len(taps_a)} knocks on {a['name']}, {len(taps_b)} on {b['name']}, {len(offsets)} matched")

    csv_ok = {}
    for s in streams:
        _, t_node, _, t_aligned = out[s["name"]]
        path = folder / f"samples_{s['name']}.csv"
        save_csv(s, t_node, t_aligned, path)
        csv_ok[s["name"]] = check_csv(path, len(s["rows"]))
    table = results({k: v[0] for k, v in out.items()}, sync, csv_ok, problems)
    save_figures(streams, out, folder, sync)

    # Wheelchair metrics, recalculated over the whole recording on the shared clock (same maths as live)
    metric_lines = None
    names = [s["name"] for s in streams]
    if use_metrics and args.frame in names and args.wheel in names:
        packed = {}
        for name in (args.frame, args.wheel):
            data = np.array(next(s for s in streams if s["name"] == name)["rows"], dtype=float)
            _, t_node, _, t_aligned = out[name]
            packed[name] = (metrics.to_samples(t_node, data[:, 3:6] / ACCEL_COUNTS_PER_G,
                                               data[:, 6:9] / GYRO_COUNTS_PER_DPS), t_aligned)
        final = metrics.run_on_recording(*packed[args.frame], *packed[args.wheel], **settings)
        metrics.save_timeline(final, folder / "metrics_timeline.csv")
        metrics.save_figure(final, folder / "fig_metrics.png")
        metric_lines = metrics.report_lines(final, args.frame, args.wheel)
        print("\nMetrics:\n  " + final.live_text().replace("\n", "\n  "))
    save_report(streams, out, table, sync, folder, stop, metric_lines)

    print("\nResults")
    for requirement, values, needs, result in table:
        print(f"  {result:<5} {requirement:<44} {' / '.join(values):>18}   needs {needs}")
    print(f"\nSaved to {folder}/  (open report.md in VS Code, Ctrl+Shift+V to view)")


if __name__ == "__main__":
    main()
