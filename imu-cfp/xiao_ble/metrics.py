"""
metrics.py - wheelchair metrics from the raw IMU data (research level info)

Incorporates the following info into the report:
- from frame sensor:
    - tilt (slope up/down and side tilt)
    - elevation gained and lost
    - surface roughness
- from wheel sensor:
    - wheel speed
    - distance
    - active time
    - number of pushes

Three ways to run it:
    live, in a second terminal while imu_ble.py is recording (it follows the CSVs as they grow):
        python metrics.py --live
    on a saved run, e.g. after changing a threshold below (no need to record again):
        python metrics.py runs/2026-12-02_140000
        This rewrites fig_metrics.png, metrics_timeline.csv and metrics.md in that run folder.
    inside imu_ble.py at the end of a recording, for the metrics section of report.md
Options: --frame IMU-1 --wheel IMU-2 --wheel-radius 0.30 --frame-forward +x --wheel-flip

The first STILL_S seconds of every recording are used to calibrate, so keep the
chair still on level ground at the start.

**ALL THRESHOLDS ARE GUESSES ATM! They need checking on known surfaces, a ramp of
known slope and a counted number of pushes before the numbers are reported as results.**

"""
import argparse
import csv
import math
import time
from collections import deque
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

# Calibration
STILL_S = 2.0 # seconds at the start used to find gravity and the gyro offsets (chair still, level floor)

# Tilt
TILT_GYRO_WEIGHT = 0.98 # complementary filter: 98% gyro (smooth), 2% accelerometer (stops drift) per sample
GRAVITY_AVERAGE_S = 0.1 # the accelerometer is averaged over 0.1 s before it corrects the tilt (calms bumps)

SLOPE_LEVEL_DEG = 1.0 # slopes smaller than this count as level for elevation (keeps tilt noise out)

# Wheel
WHEEL_RADIUS_M = 0.30 # rear wheel radius; a 24-inch wheel is about 0.30 m. Measure the real chair.
MOVING_SPEED_MS = 0.10 # faster than this = the chair is moving (counts as active time)
SPEED_SMOOTH_HZ = 3.0 # wheel speed is smoothed below this frequency before finding pushes

# Pushes
PUSH_START_MS2 = 0.30 # a push starts when the chair speeds up faster than this (m/s per s). First guess.
PUSH_END_MS2 = 0.0 # the push is over once the chair stops speeding up
PUSH_MIN_GAP_S = 0.4 # two pushes closer than this count as one (people push about once a second)
PUSH_ACCEL_WINDOW_S = 0.1 # speed-up is measured over this time, to keep sensor noise out

# Surface
SURFACE_WINDOW_S = 1.0 # roughness is measured over 1 s at a time
VIBRATION_SMOOTH_S = 0.1 # shaking = total acceleration minus its 0.1 s average (removes pushes and slopes)
SMOOTH_MAX_G = 0.05 # shaking below this = smooth (tile, lino). First guess, check on real floors.
ROUGH_MIN_G = 0.15 # shaking above this = rough (gravel, grass, broken pavement). First guess.

TICK_S = 0.1 # metrics are updated (and saved to the timeline) every 0.1 s

# Live mode
LIVE_WINDOW_S = 30 # the live window shows the last 30 s
LIVE_WAIT_S = 60 # how long --live waits for imu_ble.py to start a recording

# Helper functions

def axis_vector(name):
    """
    Turns an axis name into a unit vector.

    Parameters:
        name (str): "+x", "-x", "+y", "-y", "+z" or "-z"
    Returns:
        numpy array of 3 numbers, e.g. [1, 0, 0] for "+x"
    """
    v = np.zeros(3)
    v["xyz".index(name[-1])] = -1.0 if name.startswith("-") else 1.0
    return v


def time_step(t, last_t):
    """
    Time between two samples of the same sensor, from node time.

    Parameters:
        t (float): this sample's node time (s)
        last_t (float or None): the previous sample's node time (s), None for the first sample
    Returns:
        float: seconds since the previous sample (0.01 if there is no previous one). The node
        clock restarts at 0 after 2^32 µs, which the modulo takes care of. Gaps from lost
        samples are capped at 0.1 s so one long gap can't add a big jump.
    """
    if last_t is None:
        return 0.01
    dt = (t - last_t) % (2 ** 32 / 1e6)
    return min(dt, 0.1)


def rotate_with_gyro(v, gyro_rad_s, dt):
    """
    Turns a direction that is fixed in the room (like "up") along with the sensor, using the gyro.
    When the sensor turns one way, a fixed direction seems to turn the other way.

    Parameters:
        v (numpy array of 3): the direction in sensor axes
        gyro_rad_s (numpy array of 3): rotation speed (rad/s), offset already removed
        dt (float): time step (s)
    Returns:
        numpy array of 3: the direction after dt, in sensor axes
    """
    return v - np.cross(gyro_rad_s, v) * dt


def surface_label(vibration_g):
    """
    Names the surface from how much the frame shook.

    Parameters:
        vibration_g (float): RMS shaking over one window (g)
    Returns:
        str: "smooth", "medium" or "rough"
    """
    if vibration_g < SMOOTH_MAX_G:
        return "smooth"
    if vibration_g < ROUGH_MIN_G:
        return "medium"
    return "rough"


def minutes_seconds(s):
    """
    Formats seconds as m:ss.

    Parameters:
        s (float): seconds
    Returns:
        str, e.g. "1:05"
    """
    return f"{int(s // 60)}:{int(s % 60):02d}"


# The calculations

class WheelchairMetrics:
    """
    Keeps the running numbers for one recording. Feed it new samples with add(),
    as often as you like; read the results with live_text() and summary().
    """

    def __init__(self, wheel_radius_m=WHEEL_RADIUS_M, frame_forward="+x", wheel_flip=False):
        """
        Parameters:
            wheel_radius_m (float): rear wheel radius (m)
            frame_forward (str): which frame-sensor axis points to the front of the chair ("+x", "-y", ...)
            wheel_flip (bool): True if wheel speed comes out negative when rolling forward
                               (depends on which wheel and which way the board faces)
        """
        self.radius = wheel_radius_m
        self.forward_axis = axis_vector(frame_forward)
        self.wheel_sign = -1.0 if wheel_flip else 1.0

        # Calibration
        self.calibrated = False
        self.cal_time = 0.0
        self.cal_frame = [] # frame [ax, ay, az, gx, gy, gz] samples while still
        self.cal_wheel = [] # wheel gyro samples while still
        self.frame_gyro_offset = np.zeros(3)
        self.wheel_gyro_offset = np.zeros(3)
        self.cal_shaking_g = 0.0 # how still the chair really was (reported)

        # Frame directions, set by calibrate()
        # Placeholders until calibrate() sets the real directions from the still samples
        # (arrays rather than None, so VS Code knows these are always vectors)
        self.up = np.array([0.0, 0.0, 1.0]) # current "up" direction in frame-sensor axes, kept up to date
        self.up0 = np.array([0.0, 0.0, 1.0]) # "up" on the level floor at the start
        self.fwd = np.array([1.0, 0.0, 0.0]) # forward, level, in frame-sensor axes
        self.side = np.array([0.0, 1.0, 0.0]) # left, level, in frame-sensor axes
        self.recent_gravity = deque() # accelerometer "up" over the last GRAVITY_AVERAGE_S

        # Wheel
        self.axis_energy = np.zeros(3) # which wheel-sensor axis turns the most = the axle
        self.speed_smooth = 0.0 # smoothed chair speed (m/s)
        self.recent_speeds = deque() # (time, smoothed speed) over the last PUSH_ACCEL_WINDOW_S
        self.recent_raw = deque() # (time, speed) over the last ~50 ms, for the chair's forward acceleration
        self.wheel_time = 0.0
        self.in_push = False
        self.last_push_time = -1e9
        self.push_times = [] # wheel time of each push (s)
        self.push_ticks = [] # the same pushes on the timeline clock (s), for the figure
        self.distance = 0.0 # metres rolled, forward or back
        self.net_distance = 0.0 # forward minus back, used for elevation
        self.active_s = 0.0 # seconds moving
        self.max_speed = 0.0

        # Tilt and elevation
        self.pitch_deg = 0.0 # nose up = positive
        self.roll_deg = 0.0 # tipped to the left = positive
        self.max_up_slope = 0.0
        self.max_down_slope = 0.0
        self.max_roll = 0.0
        self.climbed = 0.0
        self.descended = 0.0

        # Surface
        self.recent_mag = deque() # total acceleration over the last VIBRATION_SMOOTH_S
        self.window_sq = [] # squared shaking in the current surface window
        self.window_moving = [] # was the chair moving, per tick in this window
        self.window_start = None
        self.vibration_g = None # latest window's shaking (g), None until the first window ends
        self.surface = "-" # latest window's surface
        self.surface_s = {"smooth": 0.0, "medium": 0.0, "rough": 0.0}
        self.windows = [] # (time, shaking g, surface or "stopped")

        self.last_frame_t = None
        self.last_wheel_t = None
        self.timeline = [] # one row per add() call after calibration

    def calibrate(self):
        """
        Uses the still samples at the start: gyro offsets for both sensors, and which
        way is up / forward / left for the frame sensor.

        Parameters:
            none (uses self.cal_frame and self.cal_wheel)
        Returns:
            nothing
        """
        f = np.array(self.cal_frame)
        acc = f[:, :3]
        self.frame_gyro_offset = f[:, 3:].mean(axis=0)
        if self.cal_wheel:
            self.wheel_gyro_offset = np.mean(self.cal_wheel, axis=0)
        self.cal_shaking_g = float(np.std(np.linalg.norm(acc, axis=1)))

        # The accelerometer at rest points up (it feels the floor pushing up against gravity)
        self.up0 = acc.mean(axis=0) / np.linalg.norm(acc.mean(axis=0))
        self.up = self.up0.copy()
        # Forward = the chosen axis with any "up" part removed, so it is level
        fwd = self.forward_axis - np.dot(self.forward_axis, self.up0) * self.up0
        self.fwd = fwd / np.linalg.norm(fwd)
        self.side = np.asarray(np.cross(self.up0, self.fwd), dtype=float) # up x forward = left
        self.calibrated = True

    def update_tilt(self, acc_g, gyro_dps, dt, forward_accel_ms2):
        """
        Updates the frame's tilt from one frame sample (complementary filter).

        Parameters:
            acc_g (numpy array of 3): frame acceleration (g)
            gyro_dps (numpy array of 3): frame rotation speed (deg/s)
            dt (float): time since the previous frame sample (s)
            forward_accel_ms2 (float): how fast the chair is speeding up (m/s^2), from the wheel sensor
        Returns:
            nothing (updates self.up, self.pitch_deg, self.roll_deg)
        """
        gyro = np.radians(gyro_dps - self.frame_gyro_offset)
        predicted = rotate_with_gyro(self.up, gyro, dt) # what the gyro says
        # Each push also pushes the accelerometer forward, which looks like tilting back.
        # The wheel sensor knows that acceleration, so take it out before using the accelerometer as "up".
        gravity = acc_g - (forward_accel_ms2 / 9.81) * self.fwd
        self.recent_gravity.append(gravity)
        if len(self.recent_gravity) > round(GRAVITY_AVERAGE_S * 100):
            self.recent_gravity.popleft()
        measured = np.mean(self.recent_gravity, axis=0)
        measured /= max(np.linalg.norm(measured), 1e-6) # what gravity says (averaged over 0.1 s)
        up = TILT_GYRO_WEIGHT * predicted + (1 - TILT_GYRO_WEIGHT) * measured
        self.up = up / np.linalg.norm(up)
        # Nose up: the forward axis points partly up, so "up" leans towards forward.
        # Tipped left: the left axis points partly down, so "up" leans away from left (hence the minus).
        self.pitch_deg = math.degrees(math.atan2(np.dot(self.up, self.fwd), np.dot(self.up, self.up0)))
        self.roll_deg = math.degrees(math.atan2(-np.dot(self.up, self.side), np.dot(self.up, self.up0)))

    def update_shaking(self, acc_g):
        """
        Adds one frame sample to the surface roughness measurement.

        Parameters:
            acc_g (numpy array of 3): frame acceleration (g)
        Returns:
            nothing (adds to self.window_sq)
        """
        mag = float(np.linalg.norm(acc_g))
        self.recent_mag.append(mag)
        if len(self.recent_mag) > round(VIBRATION_SMOOTH_S * 100):
            self.recent_mag.popleft()
        shake = mag - sum(self.recent_mag) / len(self.recent_mag)
        self.window_sq.append(shake ** 2)

    def update_wheel(self, gyro_dps, dt):
        """
        Updates speed, distance, active time and pushes from one wheel sample.

        Parameters:
            gyro_dps (numpy array of 3): wheel rotation speed (deg/s)
            dt (float): time since the previous wheel sample (s)
        Returns:
            float: the chair's forward acceleration right now (m/s^2), for the tilt correction
        """
        gyro = gyro_dps - self.wheel_gyro_offset
        self.axis_energy += gyro ** 2 * dt
        axle = int(np.argmax(self.axis_energy)) # the axis that has turned the most is the axle
        speed = self.wheel_sign * math.radians(gyro[axle]) * self.radius # m/s, + = forward

        # Smooth the speed (first-order low-pass filter)
        rc = 1 / (2 * math.pi * SPEED_SMOOTH_HZ)
        self.speed_smooth += (speed - self.speed_smooth) * dt / (rc + dt)

        self.wheel_time += dt
        self.recent_raw.append((self.wheel_time, speed))
        while self.wheel_time - self.recent_raw[0][0] > 0.05:
            self.recent_raw.popleft()
        span_raw = self.wheel_time - self.recent_raw[0][0]
        forward_accel = (speed - self.recent_raw[0][1]) / span_raw if span_raw > 0 else 0.0
        self.distance += abs(speed) * dt
        self.net_distance += speed * dt
        if abs(self.speed_smooth) > MOVING_SPEED_MS:
            self.active_s += dt
        self.max_speed = max(self.max_speed, abs(self.speed_smooth))

        # Push = the chair speeding up (forward or backward). Speed-up measured over PUSH_ACCEL_WINDOW_S.
        self.recent_speeds.append((self.wheel_time, abs(self.speed_smooth)))
        while self.wheel_time - self.recent_speeds[0][0] > PUSH_ACCEL_WINDOW_S:
            self.recent_speeds.popleft()
        span = self.wheel_time - self.recent_speeds[0][0]
        if span < PUSH_ACCEL_WINDOW_S * 0.8:
            return forward_accel
        speed_up = (abs(self.speed_smooth) - self.recent_speeds[0][1]) / span
        if not self.in_push and speed_up > PUSH_START_MS2:
            self.in_push = True
            if self.wheel_time - self.last_push_time >= PUSH_MIN_GAP_S:
                self.push_times.append(self.wheel_time)
            self.last_push_time = self.wheel_time
        elif self.in_push and speed_up < PUSH_END_MS2:
            self.in_push = False
        return forward_accel

    def end_surface_window(self, t):
        """
        Closes the current 1 s surface window and labels it.

        Parameters:
            t (float): time at the end of the window (s)
        Returns:
            nothing
        """
        moving = sum(self.window_moving) / max(len(self.window_moving), 1)
        if self.window_sq:
            self.vibration_g = math.sqrt(sum(self.window_sq) / len(self.window_sq))
        if self.window_sq and moving >= 0.5: # only label surfaces while rolling, standing still says nothing
            self.surface = surface_label(self.vibration_g)
            self.surface_s[self.surface] += SURFACE_WINDOW_S
        else:
            self.surface = "stopped"
        self.windows.append((t, self.vibration_g if self.window_sq else float("nan"), self.surface))
        self.window_sq, self.window_moving, self.window_start = [], [], t

    def add(self, t, frame, wheel):
        """
        Adds the samples that arrived since the last call (call it about every TICK_S).

        Parameters:
            t (float): current time (s), any clock, used for the timeline and surface windows
            frame (list): new frame samples, each (node_time_s, [ax, ay, az] g, [gx, gy, gz] deg/s)
            wheel (list): new wheel samples, same format
        Returns:
            nothing
        """
        if not self.calibrated:
            for tn, acc, gyr in frame:
                self.cal_time += time_step(tn, self.last_frame_t)
                self.last_frame_t = tn
                self.cal_frame.append(list(acc) + list(gyr))
            for tn, _, gyr in wheel:
                self.last_wheel_t = tn
                self.cal_wheel.append(gyr)
            if self.cal_time >= STILL_S and len(self.cal_frame) >= 10:
                self.calibrate()
                self.window_start = t
            return

        net_before = self.net_distance
        accels = [] # chair's forward acceleration at each wheel sample in this tick
        for tn, _, gyr in wheel:
            dt = time_step(tn, self.last_wheel_t)
            self.last_wheel_t = tn
            accels.append(self.update_wheel(np.asarray(gyr, float), dt))
        pitches = []
        for k, (tn, acc, gyr) in enumerate(frame):
            dt = time_step(tn, self.last_frame_t)
            self.last_frame_t = tn
            acc, gyr = np.asarray(acc, float), np.asarray(gyr, float)
            # Use the wheel sample from the same part of the tick (both sensors run at 100 Hz)
            a_fwd = accels[min(k * len(accels) // len(frame), len(accels) - 1)] if accels else 0.0
            self.update_tilt(acc, gyr, dt, a_fwd)
            self.update_shaking(acc)
            pitches.append(self.pitch_deg)

        self.push_ticks += [t] * (len(self.push_times) - len(self.push_ticks)) # pushes found in this tick
        moving = abs(self.speed_smooth) > MOVING_SPEED_MS
        # Elevation: distance rolled in this tick times the sine of the slope.
        # Signed distance, so rolling backwards down a ramp still counts as going down.
        if pitches and moving:
            slope = np.mean(pitches)
            if abs(slope) < SLOPE_LEVEL_DEG:
                slope = 0.0
            rise = (self.net_distance - net_before) * math.sin(math.radians(slope))
            if rise > 0:
                self.climbed += rise
            else:
                self.descended -= rise
            self.max_up_slope = max(self.max_up_slope, self.pitch_deg)
            self.max_down_slope = min(self.max_down_slope, self.pitch_deg)
            self.max_roll = max(self.max_roll, abs(self.roll_deg))

        self.window_moving.append(moving)
        if t - self.window_start >= SURFACE_WINDOW_S:
            self.end_surface_window(t)

        self.timeline.append([t, self.speed_smooth, self.distance, self.active_s, len(self.push_times),
                              self.pitch_deg, self.roll_deg, self.climbed, self.descended,
                              self.vibration_g, self.surface])

    def live_text(self):
        """
        Two lines for the live plot and terminal.

        Parameters:
            none
        Returns:
            str
        """
        if not self.calibrated:
            left = max(STILL_S - self.cal_time, 0)
            return f"Calibrating: keep the chair still on level ground ({left:.1f} s)"
        vib = f" ({self.vibration_g:.2f} g)" if self.vibration_g is not None else ""
        return (f"Pushes {len(self.push_times):<4d}  Speed {self.speed_smooth:+.2f} m/s   "
                f"Distance {self.distance:6.1f} m   Active {minutes_seconds(self.active_s)}\n"
                f"Slope {self.pitch_deg:+5.1f}°  Side tilt {self.roll_deg:+5.1f}°   "
                f"Up {self.climbed:.2f} m  Down {self.descended:.2f} m   Surface {self.surface}{vib}")

    def summary(self):
        """
        The totals for the report.

        Parameters:
            none
        Returns:
            dict of results (see the keys below), or None if calibration never finished
        """
        if not self.calibrated:
            return None
        active_min = self.active_s / 60
        moving_total = sum(self.surface_s.values())
        return {
            "pushes": len(self.push_times),
            "push_rate": len(self.push_times) / active_min if active_min > 0 else 0.0,
            "distance_m": self.distance,
            "active_s": self.active_s,
            "mean_speed": self.distance / self.active_s if self.active_s > 0 else 0.0,
            "max_speed": self.max_speed,
            "max_up_slope": self.max_up_slope,
            "max_down_slope": self.max_down_slope,
            "max_roll": self.max_roll,
            "climbed_m": self.climbed,
            "descended_m": self.descended,
            "surface_pct": {k: (100 * v / moving_total if moving_total else 0.0) for k, v in self.surface_s.items()},
            "cal_shaking_g": self.cal_shaking_g,
            "axle_axis": "xyz"[int(np.argmax(self.axis_energy))],
        }


# Running on a whole recording (after it stops)

def to_samples(t_node, acc_g, gyr_dps):
    """
    Packs one sensor's arrays into the sample format add() takes.

    Parameters:
        t_node (numpy array): node time of each sample (s)
        acc_g (numpy array, n x 3): acceleration (g)
        gyr_dps (numpy array, n x 3): rotation speed (deg/s)
    Returns:
        list of (node_time_s, acc, gyro)
    """
    return list(zip(t_node, acc_g, gyr_dps))


def run_on_recording(frame, frame_t, wheel, wheel_t, **settings):
    """
    Runs the metrics over a finished recording, in TICK_S steps, the same way as live.

    Parameters:
        frame, wheel (lists): each sensor's samples from to_samples()
        frame_t, wheel_t (numpy arrays): each sample's time on the shared (aligned) clock (s)
        settings: wheel_radius_m, frame_forward, wheel_flip (see WheelchairMetrics)
    Returns:
        WheelchairMetrics with everything filled in
    """
    m = WheelchairMetrics(**settings)
    start = min(frame_t[0], wheel_t[0])
    end = max(frame_t[-1], wheel_t[-1])
    i = j = 0
    t = start + TICK_S
    while t <= end + TICK_S:
        i2 = np.searchsorted(frame_t, t)
        j2 = np.searchsorted(wheel_t, t)
        m.add(t - start, frame[i:i2], wheel[j:j2])
        i, j = i2, j2
        t += TICK_S
    return m


def save_timeline(m, path):
    """
    Saves the metrics every TICK_S to a CSV file.

    Parameters:
        m (WheelchairMetrics): after run_on_recording()
        path (Path): where to save
    Returns:
        nothing
    """
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["time_s", "speed_m_s", "distance_m", "active_s", "pushes", "slope_deg", "side_tilt_deg",
                    "climbed_m", "descended_m", "shaking_g", "surface"])
        for r in m.timeline:
            vib = "" if r[9] is None else f"{r[9]:.4f}"
            w.writerow([f"{r[0]:.1f}", f"{r[1]:.3f}", f"{r[2]:.2f}", f"{r[3]:.1f}", r[4], f"{r[5]:.2f}",
                        f"{r[6]:.2f}", f"{r[7]:.3f}", f"{r[8]:.3f}", vib, r[10]])


def save_figure(m, path):
    """
    Saves fig_metrics.png: speed with each push marked, tilt, elevation, and shaking per second.

    Parameters:
        m (WheelchairMetrics): after run_on_recording()
        path (Path): where to save
    Returns:
        nothing
    """
    if not m.timeline:
        return
    tl = np.array([r[:9] for r in m.timeline], dtype=float)
    t = tl[:, 0]
    fig, axes = plt.subplots(4, 1, figsize=(10, 9), sharex=True)

    axes[0].plot(t, tl[:, 1], color="#2a78d6", lw=1.5)
    for k, tp in enumerate(m.push_ticks):
        axes[0].axvline(tp, color="#eb6834", lw=0.8, alpha=0.7, label="push" if k == 0 else None)
    axes[0].set_ylabel("speed (m/s)")
    axes[0].set_title(f"{len(m.push_times)} pushes, {m.distance:.1f} m", loc="left")
    if m.push_times:
        axes[0].legend(loc="upper right")

    axes[1].plot(t, tl[:, 5], color="#2a78d6", lw=1.5, label="slope (nose up +)")
    axes[1].plot(t, tl[:, 6], color="#1baf7a", lw=1.2, label="side tilt (left +)")
    axes[1].set_ylabel("tilt (deg)")
    axes[1].legend(loc="upper right")

    axes[2].plot(t, tl[:, 7], color="#eb6834", lw=1.5, label="climbed")
    axes[2].plot(t, tl[:, 8], color="#2a78d6", lw=1.5, label="descended")
    axes[2].set_ylabel("elevation (m)")
    axes[2].legend(loc="upper left")

    if m.windows:
        w = np.array([[x[0], x[1]] for x in m.windows], dtype=float)
        stopped = np.array([x[2] == "stopped" for x in m.windows])
        axes[3].step(w[:, 0], w[:, 1], where="pre", color="#2a78d6", lw=1.5, label="rolling")
        axes[3].plot(w[stopped, 0], w[stopped, 1], "o", color="gray", ms=3, label="stopped (not labelled)")
        axes[3].axhline(SMOOTH_MAX_G, color="gray", linestyle="--", lw=1)
        axes[3].axhline(ROUGH_MIN_G, color="gray", linestyle="--", lw=1)
        axes[3].text(t[0], SMOOTH_MAX_G, " smooth below", va="bottom", fontsize=8, color="gray")
        axes[3].text(t[0], ROUGH_MIN_G, " rough above", va="bottom", fontsize=8, color="gray")
        axes[3].legend(loc="upper left")
    axes[3].set_ylabel("shaking (g)")
    axes[3].set_xlabel("time (s)")

    for ax in axes:
        ax.grid(True, alpha=0.3)
    fig.suptitle("Wheelchair metrics (first guesses at thresholds, not yet validated)", x=0.01, ha="left")
    fig.tight_layout()
    fig.savefig(path, dpi=200)
    plt.close(fig)


def report_lines(m, frame_name, wheel_name):
    """
    The metrics section for report.md (or metrics.md).

    Parameters:
        m (WheelchairMetrics): after run_on_recording()
        frame_name, wheel_name (str): sensor names, for the text
    Returns:
        list of str (markdown lines)
    """
    s = m.summary()
    L = ["## Wheelchair metrics (research level)", ""]
    if s is None:
        return L + [f"Not calculated: the recording was shorter than the {STILL_S:.0f} s calibration.", ""]
    pct = s["surface_pct"]
    L += [f"Frame sensor {frame_name}, wheel sensor {wheel_name} (axle = its {s['axle_axis']} axis), "
          f"wheel radius {m.radius:.2f} m.", "",
          "| Metric | Value |", "|---|---|",
          f"| Pushes | {s['pushes']} ({s['push_rate']:.0f} per active minute) |",
          f"| Distance | {s['distance_m']:.1f} m |",
          f"| Active time (moving) | {minutes_seconds(s['active_s'])} |",
          f"| Speed while moving, mean / max | {s['mean_speed']:.2f} / {s['max_speed']:.2f} m/s |",
          f"| Steepest slope, up / down | {s['max_up_slope']:+.1f}° / {s['max_down_slope']:+.1f}° |",
          f"| Largest side tilt | {s['max_roll']:.1f}° |",
          f"| Elevation, climbed / descended | {s['climbed_m']:.2f} / {s['descended_m']:.2f} m |",
          f"| Surface while rolling, smooth / medium / rough | {pct['smooth']:.0f}% / {pct['medium']:.0f}% / {pct['rough']:.0f}% |",
          "",
          "**How these are worked out.** Slope and side tilt come from the frame sensor: the gyro tracks tilt "
          "smoothly and the accelerometer's sense of gravity slowly corrects its drift. Speed and distance come "
          "from how fast the wheel turns times the wheel radius. A push is counted each time the chair speeds up "
          f"faster than {PUSH_START_MS2} m/s². Elevation adds up distance × sin(slope) while moving, "
          f"counting slopes under {SLOPE_LEVEL_DEG}° as level. Surface is "
          f"how much the frame shakes over each second, labelled smooth below {SMOOTH_MAX_G} g and rough above "
          f"{ROUGH_MIN_G} g.", "",
          f"**Limits.** The first {STILL_S:.0f} s were taken as still and level (shaking then: "
          f"{s['cal_shaking_g']:.3f} g, should be under about 0.01). All thresholds are first guesses: they need "
          "checking against counted pushes, a ramp of known slope and known floors before these numbers are "
          "results. Elevation from slope × distance is only as good as both; small errors add up over a long "
          "session. Surface shaking also rises with speed, and only shaking below the accelerometer's ~23 Hz "
          "filter is seen (faster vibration is filtered out on the sensor so it can't fold into slower shaking).", "",
          "![metrics](fig_metrics.png)", ""]
    return L


def load_run_csv(path):
    """
    Reads one samples_<name>.csv saved by imu_ble.py.

    Parameters:
        path (Path): the CSV file
    Returns:
        t_aligned (numpy array, s), t_node (numpy array, s), acc_g (n x 3), gyr_dps (n x 3)
    """
    with open(path) as f:
        rows = list(csv.DictReader(f))
    col = lambda k: np.array([float(r[k]) for r in rows])
    acc = np.column_stack([col(k) for k in ("ax_g", "ay_g", "az_g")])
    gyr = np.column_stack([col(k) for k in ("gx_dps", "gy_dps", "gz_dps")])
    return col("aligned_time_s"), col("node_time_s"), acc, gyr


# Live mode: following the CSVs while imu_ble.py writes them

def newest_recording(runs):
    """
    Finds the recording imu_ble.py is writing right now: the newest run folder without a report.md.

    Parameters:
        runs (Path): the runs folder
    Returns:
        Path of that run folder, or None if there isn't one
    """
    if not runs.is_dir():
        return None
    folders = sorted(f for f in runs.iterdir() if f.is_dir() and not (f / "report.md").exists())
    return folders[-1] if folders else None


class CsvFollower:
    """
    Reads a CSV file that another program is still writing, a few new rows at a time.
    """

    def __init__(self, path):
        """
        Parameters:
            path (Path): the samples_<name>.csv being written by imu_ble.py
        """
        self.f = open(path, newline="")
        self.columns = None # column name -> position, from the header
        self.partial = "" # a line that was only half written last time

    def new_samples(self):
        """
        Reads the rows added since the last call.

        Parameters:
            none
        Returns:
            list of (node_time_s, [ax, ay, az] g, [gx, gy, gz] deg/s)
        """
        samples = []
        while True:
            line = self.f.readline()
            if not line:
                break
            line = self.partial + line
            if not line.endswith("\n"): # the writer is mid-line: keep it for next time
                self.partial = line
                break
            self.partial = ""
            values = line.strip().split(",")
            if self.columns is None:
                self.columns = {name: i for i, name in enumerate(values)}
                continue
            c = self.columns
            samples.append((float(values[c["node_time_s"]]),
                            [float(values[c[k]]) for k in ("ax_g", "ay_g", "az_g")],
                            [float(values[c[k]]) for k in ("gx_dps", "gy_dps", "gz_dps")]))
        return samples


def setup_live_plot():
    """
    Opens the live metrics window: speed with pushes on top, slope and side tilt below.

    Parameters:
        none
    Returns:
        fig (matplotlib Figure), parts (dict of the lines and text to update)
    """
    plt.ion()
    fig, (ax_v, ax_t) = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    parts = {"speed": ax_v.plot([], [], color="#2a78d6", lw=1.5)[0],
             "pushes": ax_v.plot([], [], "v", color="#eb6834", ms=8, label="push")[0],
             "slope": ax_t.plot([], [], color="#2a78d6", lw=1.5, label="slope (nose up +)")[0],
             "side": ax_t.plot([], [], color="#1baf7a", lw=1.2, label="side tilt (left +)")[0],
             "text": fig.text(0.01, 0.985, "", fontsize=11, family="monospace", va="top"),
             "axes": (ax_v, ax_t)}
    ax_v.set_ylim(-0.5, 2.0)
    ax_v.set_ylabel("speed (m/s)")
    ax_v.legend(loc="upper left")
    ax_t.set_ylim(-15, 15)
    ax_t.set_ylabel("tilt (deg)")
    ax_t.set_xlabel("seconds before now")
    ax_t.set_xlim(-LIVE_WINDOW_S, 0)
    ax_t.legend(loc="upper left")
    for ax in (ax_v, ax_t):
        ax.grid(True, alpha=0.3)
    fig.tight_layout(rect=(0, 0, 1, 0.9)) # room for the two text lines at the top
    plt.show(block=False)
    return fig, parts


def update_live_plot(fig, parts, m):
    """
    Redraws the live metrics window with the last LIVE_WINDOW_S seconds.

    Parameters:
        fig (matplotlib Figure), parts (dict): from setup_live_plot()
        m (WheelchairMetrics): the running metrics
    Returns:
        nothing
    """
    parts["text"].set_text(m.live_text())
    if m.timeline:
        tl = np.array([r[:7] for r in m.timeline[-round(LIVE_WINDOW_S / TICK_S):]], dtype=float)
        now = m.timeline[-1][0]
        x = tl[:, 0] - now
        parts["speed"].set_data(x, tl[:, 1])
        parts["slope"].set_data(x, tl[:, 5])
        parts["side"].set_data(x, tl[:, 6])
        recent = [p - now for p in m.push_ticks if p >= now - LIVE_WINDOW_S]
        speed_at = np.interp(recent, x, tl[:, 1]) if recent else []
        parts["pushes"].set_data(recent, np.asarray(speed_at) + 0.15) # marker just above the speed line
    fig.canvas.draw_idle()
    plt.pause(0.001)


def follow_live(runs, frame, wheel, settings):
    """
    Follows a recording while imu_ble.py writes it, and shows the metrics live.
    Stops when imu_ble.py finishes (report.md appears) or the window is closed.

    Parameters:
        runs (Path): the runs folder imu_ble.py writes into
        frame, wheel (str): sensor names
        settings (dict): wheel_radius_m, frame_forward, wheel_flip
    Returns:
        WheelchairMetrics with everything so far, or None if no recording was found
    """
    print(f"Waiting for imu_ble.py to start recording (looking in {runs}/)...")
    waited = 0.0
    folder = None
    while waited < LIVE_WAIT_S:
        folder = newest_recording(runs)
        paths = [folder / f"samples_{n}.csv" for n in (frame, wheel)] if folder else []
        # Both files there, and written in the last few seconds (so not an old, unfinished run)
        if paths and all(q.exists() and time.time() - q.stat().st_mtime < 5 for q in paths):
            break
        folder = None
        time.sleep(0.5)
        waited += 0.5
    if folder is None:
        print(f"No recording with samples_{frame}.csv and samples_{wheel}.csv found. Is imu_ble.py running?")
        return None

    print(f"Following {folder}/ ({frame} = frame, {wheel} = wheel). Close the window or Ctrl+C to stop.")
    follow_f = CsvFollower(folder / f"samples_{frame}.csv")
    follow_w = CsvFollower(folder / f"samples_{wheel}.csv")
    m = WheelchairMetrics(**settings)
    fig, parts = setup_live_plot()
    start = time.perf_counter()
    last_print = 0.0
    try:
        while True:
            done = (folder / "report.md").exists() # imu_ble.py has finished
            now = time.perf_counter() - start
            m.add(now, follow_f.new_samples(), follow_w.new_samples())
            if not plt.get_fignums(): # window closed
                break
            update_live_plot(fig, parts, m)
            if now - last_print >= 1:
                print(f"{now:6.1f} s   " + m.live_text().replace("\n", "\n         "))
                last_print = now
            if done:
                print(f"\nimu_ble.py finished. Final numbers are in {folder}/report.md.")
                break
            time.sleep(max(0.0, TICK_S - (time.perf_counter() - start - now)))
    except KeyboardInterrupt:
        pass
    return m


# Main function

def main():
    """
    Recalculates the metrics for a saved run folder and writes metrics.md,
    fig_metrics.png and metrics_timeline.csv into it.

    Parameters:
        none (from the command line, see the top of this file)
    Returns:
        nothing
    """
    p = argparse.ArgumentParser(description="Wheelchair metrics, live (--live) or for a saved run.")
    p.add_argument("run", nargs="?", help="saved run folder, e.g. runs/2026-12-02_140000")
    p.add_argument("--live", action="store_true", help="follow the recording imu_ble.py is making now")
    p.add_argument("--runs", default="runs", help="where imu_ble.py saves runs (for --live)")
    p.add_argument("--frame", default="IMU-1", help="name of the frame sensor")
    p.add_argument("--wheel", default="IMU-2", help="name of the wheel sensor")
    p.add_argument("--wheel-radius", type=float, default=WHEEL_RADIUS_M, help="rear wheel radius (m)")
    p.add_argument("--frame-forward", default="+x", help="frame-sensor axis pointing forward, e.g. +x or -y")
    p.add_argument("--wheel-flip", action="store_true", help="use if speed is negative when rolling forward")
    args = p.parse_args()
    settings = {"wheel_radius_m": args.wheel_radius, "frame_forward": args.frame_forward,
                "wheel_flip": args.wheel_flip}

    if args.live:
        follow_live(Path(args.runs), args.frame, args.wheel, settings)
        return
    if not args.run:
        p.error("give a run folder, or --live")

    folder = Path(args.run)
    ft, fn, fa, fg = load_run_csv(folder / f"samples_{args.frame}.csv")
    wt, wn, wa, wg = load_run_csv(folder / f"samples_{args.wheel}.csv")
    m = run_on_recording(to_samples(fn, fa, fg), ft, to_samples(wn, wa, wg), wt, **settings)
    save_timeline(m, folder / "metrics_timeline.csv")
    save_figure(m, folder / "fig_metrics.png")
    (folder / "metrics.md").write_text("\n".join([f"# Wheelchair metrics: {folder.name}", ""]
                                                 + report_lines(m, args.frame, args.wheel)))
    print(m.live_text())
    print(f"Saved metrics.md, fig_metrics.png and metrics_timeline.csv to {folder}/")


if __name__ == "__main__":
    main()
