"""
imu_ble.py - wireless live data script

Wireless version of imu_cfp.py. Connects to the XIAO nodes over Bluetooth
(xiao_ble.ino), shows their data live, saves it to CSV, and checks it against
our requirements when you stop.

How to run (nodes powered on):
    python imu_ble.py
That connects to IMU-1 and IMU-2. To choose the sensors:
    python imu_ble.py --sensors IMU-1

Options:
    --seconds 60 -> stop automatically after 60 s
    --no-plot -> no live plot (screen delay R10 is then not measured)
    --taps -> also run the tap test for timing between sensors (R8)
    --notes "..." -> setup notes saved in the report
Stop with Ctrl+C or by closing the plot window.

No filtering or processing: raw sensor counts are only converted to g and deg/s.
"""
import argparse
import asyncio
import csv
import struct
import time
from datetime import datetime
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from bleak import BleakClient, BleakScanner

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

# Tap test settings (R8)
TAP_THRESHOLD_G = 2.0 # a knock = total acceleration above 2 g (still = 1 g)
TAP_MIN_SPACING_S = 0.5 # crossings closer than this count as one knock
TAP_MATCH_WINDOW_S = 0.2 # knocks further apart than this are not the same knock

# Live plot settings
PLOT_WINDOW_S = 5 # the live plot shows the last 5 seconds
PLOT_EVERY_S = 0.1 # redraw the plot 10 times per second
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
            disconnects: laptop times the connection dropped
    """
    return {"name": name, "rows": [], "frames": [], "battery": [], "offset": None,
            "node_s": None, "disconnects": []}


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


async def connect(stream, t0):
    """
    Finds a node by name, connects, and starts receiving data.

    Parameters:
        stream (dict): the sensor's record from new_stream()
        t0 (float): laptop clock at the start of recording
    Returns:
        BleakClient: the connection. Stops the script if the node isn't found.
    """
    name = stream["name"]
    print(f"Looking for {name}...")
    device = await BleakScanner.find_device_by_name(name, timeout=SCAN_TIMEOUT_S)
    if device is None:
        raise SystemExit(f"Couldn't find {name}. Check it is on, not connected to anything "
                         f"else, and that NODE_NAME is {name} in xiao_ble.ino.")

    def on_disconnect(_):
        stream["disconnects"].append(time.perf_counter() - t0)
        print(f"\n!! {name} disconnected")

    client = BleakClient(device, disconnected_callback=on_disconnect)
    await client.connect()
    on_data, on_battery = make_handlers(stream, t0)
    await client.start_notify(DATA_UUID, on_data)
    await client.start_notify(BATTERY_UUID, on_battery)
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
        if s["rows"]:
            s["frames"].append([drawn, s["rows"][-1][1]])


async def record(streams, seconds, show_plot, t0):
    """
    Connects to every sensor and records until stopped, showing the data live.

    Parameters:
        streams (list of dicts): from new_stream(), filled in as data arrives
        seconds (float or None): stop after this many seconds, or None to run until stopped
        show_plot (bool): True to show the live plot
        t0 (float): laptop clock at the start of recording
    Returns:
        nothing (the data is in streams)
    """
    clients = []
    try:
        for s in streams: # one at a time, more reliable than scanning for both at once
            clients.append(await connect(s, t0))
        for s in streams: # drop data that arrived while the others were connecting
            s["rows"].clear()
            s["offset"] = s["node_s"] = None
        print("Recording. Press Ctrl+C or close the plot to stop.\n")

        fig = lines = None
        if show_plot:
            fig, lines = setup_plot([s["name"] for s in streams])
        start = time.perf_counter() - t0
        last_draw = last_print = 0.0
        while True:
            await asyncio.sleep(0.01) # lets incoming messages be processed
            now = time.perf_counter() - t0
            if seconds and now - start >= seconds:
                break
            if show_plot and now - last_draw >= PLOT_EVERY_S:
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
        for c in clients:
            try:
                await c.disconnect()
            except Exception:
                pass
        plt.close("all")


def analyze(rows, frames):
    """
    Works out the numbers checked against the requirements, for one sensor.

    Parameters:
        rows (list of lists): the sensor's samples
        frames (list of lists): the sensor's plot redraws
    Returns:
        m (dict): the results, with keys
            samples, duration_s, rate_hz, median_gap_ms, regular_pct, longest_gap_ms,
            lost, lost_pct, latency_ms (median, 95th percentile), screen_delay_ms
            (median, 95th percentile) or None, complete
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

    m["complete"] = not np.isnan(data).any() # R17: no missing values anywhere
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


def results(ms, sync):
    """
    Compares the measured numbers with the requirements, for every sensor.

    Parameters:
        ms (dict): for each sensor name, its results from analyze()
        sync (dict or None): tap test results from main(), or None if not run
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
    row("R17 Raw data export", ["yes" if ms[k]["complete"] else "no" for k in names], "pass",
        [ms[k]["complete"] for k in names])

    if sync and len(sync["offsets"]):
        worst = np.max(np.abs(sync["offsets"]))
        table.append((f"R8 Timing between sensors ({sync['pair']}, worst of {len(sync['offsets'])} knocks)",
                      [f"{worst:.0f} ms"], f"≤ {SYNC_MAX_MS} ms", verdict(worst <= SYNC_MAX_MS)))
    else:
        table.append(("R8 Timing between sensors (tap test)", ["-"], f"≤ {SYNC_MAX_MS} ms", "n/a"))
    return table


def save_csv(stream, t_node, t_aligned, path):
    """
    Saves one sensor's samples to a CSV file: raw counts plus values in g and deg/s.

    Parameters:
        stream (dict): the sensor's record
        t_node (numpy array): node time of each sample (s), from analyze()
        t_aligned (numpy array): laptop-clock time of each sample (s), from analyze()
        path (Path): where to save the file
    Returns:
        nothing
    """
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["laptop_arrival_s", "aligned_time_s", "node_time_s", "sample_num",
                    "ax_raw", "ay_raw", "az_raw", "gx_raw", "gy_raw", "gz_raw",
                    "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps"])
        for r, tn, ta in zip(stream["rows"], t_node, t_aligned):
            acc = [v / ACCEL_COUNTS_PER_G for v in r[3:6]]
            gyr = [v / GYRO_COUNTS_PER_DPS for v in r[6:9]]
            # 4 decimals for g and 2 for deg/s match the sensor's resolution (~0.0005 g, ~0.07 deg/s)
            w.writerow([f"{r[0]:.4f}", f"{ta:.6f}", f"{tn:.6f}", r[2], *r[3:9],
                        *[f"{v:.4f}" for v in acc], *[f"{v:.2f}" for v in gyr]])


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


def save_report(streams, out, table, sync, folder, notes):
    """
    Writes report.md: the pass/fail table, what each result means, a data
    summary per sensor and the figures.

    Parameters:
        streams (list of dicts): the sensors' records
        out (dict): for each sensor name, (m, t_node, dt, t_aligned) from analyze()
        table (list of tuples): pass/fail table from results()
        sync (dict or None): tap test results, or None
        folder (Path): the run folder to save into
        notes (str): setup notes from --notes (can be empty)
    Returns:
        nothing (writes report.md)
    """
    names = [s["name"] for s in streams]
    ms = {k: out[k][0] for k in names}

    L = [f"# CFP results (wireless): {folder.name}", ""] # L = the report's lines
    if notes:
        L += [f"Setup: {notes}", ""]
    L += [f"{len(names)} XIAO nRF52840 Sense node(s) ({', '.join(names)}) streaming at the same time over "
          f"Bluetooth Low Energy to a laptop. "
          + " ".join(f"{k}: {ms[k]['samples']} samples over {ms[k]['duration_s']:.1f} s." for k in names), "",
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
        L += ["**Screen delay (R10).** From the moment a sample was read to the moment it was on screen, "
              "median / 95th percentile: "
              + ", ".join(f"{k} {ms[k]['screen_delay_ms'][0]:.0f} / {ms[k]['screen_delay_ms'][1]:.0f} ms" for k in delays)
              + ". This includes the radio, waiting in a message, waiting for the next redraw, and drawing itself.", ""]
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
        L += ["**Disconnections.** " + ", ".join(disc) + ". Data after a disconnection is missing from that sensor.", ""]
    batt = [s for s in streams if s["battery"]]
    if batt:
        L += ["**Battery.** Voltage at start and end of the run: "
              + ", ".join(f"{s['name']} {s['battery'][0][1]:.2f} V → {s['battery'][-1][1]:.2f} V" for s in batt)
              + ". A full LiPo is about 4.2 V and nearly empty around 3.3 V. With USB plugged in and no battery "
                "this number is meaningless. Battery life (R16) needs its own long test.", ""]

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
    p.add_argument("--seconds", type=float, default=None, help="stop automatically after this many seconds")
    p.add_argument("--no-plot", action="store_true", help="no live plot")
    p.add_argument("--taps", action="store_true", help="run the tap test for timing between sensors (R8)")
    p.add_argument("--notes", default="", help="setup notes saved in the report")
    args = p.parse_args()

    streams = [new_stream(name) for name in args.sensors]
    t0 = time.perf_counter() # laptop clock: high resolution and never jumps
    try:
        asyncio.run(record(streams, args.seconds, not args.no_plot, t0))
    except KeyboardInterrupt: # Ctrl+C: the data recorded so far is kept
        pass

    streams = [s for s in streams if len(s["rows"]) >= 10]
    if not streams:
        raise SystemExit("Too little data was recorded to analyse.")
    for s in streams:
        s["rows"].sort(key=lambda r: r[2]) # sample-number order (BLE keeps order, this is just a safety net)

    folder = Path("runs") / datetime.now().strftime("%Y-%m-%d_%H%M%S") # one folder per run
    folder.mkdir(parents=True)
    out = {s["name"]: analyze(s["rows"], s["frames"]) for s in streams}

    sync = None
    if args.taps and len(streams) >= 2:
        a, b = streams[0], streams[1]
        taps_a = find_taps(out[a["name"]][3], a["rows"])
        taps_b = find_taps(out[b["name"]][3], b["rows"])
        offsets = tap_offsets(taps_a, taps_b)
        sync = {"pair": f"{a['name']} and {b['name']}", "offsets": offsets,
                "first_tap": taps_a[0] if len(taps_a) else None}
        print(f"Tap test: {len(taps_a)} knocks on {a['name']}, {len(taps_b)} on {b['name']}, {len(offsets)} matched")

    table = results({k: v[0] for k, v in out.items()}, sync)
    for s in streams:
        _, t_node, _, t_aligned = out[s["name"]]
        save_csv(s, t_node, t_aligned, folder / f"samples_{s['name']}.csv")
    save_figures(streams, out, folder, sync)
    save_report(streams, out, table, sync, folder, args.notes)

    print("\nResults")
    for requirement, values, needs, result in table:
        print(f"  {result:<5} {requirement:<44} {' / '.join(values):>18}   needs {needs}")
    print(f"\nSaved to {folder}/  (open report.md in VS Code, Ctrl+Shift+V to view)")


if __name__ == "__main__":
    main()
