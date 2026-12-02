"""
test_imu_ble.py - test set for imu_ble.py and metrics.py, no hardware needed

Runs imu_ble.py against simulated XIAO nodes that send exactly the same Bluetooth
messages as xiao_ble.ino (same byte format, 5 samples per message, 100 Hz), and
checks that every situation ends the way it should: normal runs pass, and every
kind of failure is caught, saved and reported.

How to run (from imu-cfp/xiao_ble, venv active):
    pip install pytest
    python -m pytest test_imu_ble.py -v
It takes about a minute: the simulated nodes send data in real time.

What is NOT tested here: the firmware itself (xiao_ble.ino) and real Bluetooth.
Those need the boards: upload the firmware, check the Serial Monitor says
"settings checked", and do one real run.

Where the simulated data comes from (no literature search was used):
- Message format and timing: copied from xiao_ble.ino (sendPacket, addSample,
  imuReadAll). 4 bytes first sample number, then 16 bytes per sample (uint32
  timestamp in us, then ax, ay, az, gx, gy, gz as int16), up to 5 samples per
  message, timestamps 10,000 us apart, 32-bit node clock that wraps around.
- Scale: about 2049 counts = 1 g, from the LSM6DS3TR-C datasheet sensitivity of
  0.488 mg per count at +-16 g (the same constant imu_ble.py uses).
- Our own rough choices, not from published data: the noise (a few counts), the
  knock size (about 4 g for one sample), a sensor lying still (1 g on z), and
  the failure timings (drop at 1.5 s, every 10th message lost, ...).

So these tests prove that imu_ble.py's logic handles each situation correctly.
They do not prove that real sensors and real Bluetooth behave like the simulation:
real noise, vibration, Bluetooth timing jitter and how macOS reports a dropped
connection are not modelled. To close that gap, record the raw Bluetooth messages
of a short real session with the boards and add a test that replays them.
"""
import asyncio
import os
import random
import struct
import subprocess
import sys
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg") # no plot windows during tests
import matplotlib.pyplot as plt
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import imu_ble # noqa: E402  (has to come after the path is set)

# Simulated nodes

NODES = {}  # node name -> its behaviour for the current test (see node())
RUN = {"stop_after": None, "close_plot_after": None, "bluetooth_off": False}


def node(**behaviour):
    """
    Describes how one simulated node behaves.

    Parameters (all optional):
        drop_at (float): seconds after connecting when it disconnects (battery, cable, range)
        stall_at (float): seconds after connecting when it stops sending but stays connected
        frozen (tuple): (start, end) seconds where all six values stay exactly the same
        taps (list of float): seconds where the board is knocked (about 4 g for one sample)
        lose_every (int): drop every n-th Bluetooth message (messages lost on the radio)
        clock_start_us (int): the node clock's value at the start (to test it rolling over)
        refuse (bool): found, but refuses to connect
    Returns:
        dict with the behaviour
    """
    b = {"drop_at": None, "stall_at": None, "frozen": None, "taps": [], "lose_every": 0,
         "clock_start_us": random.randint(0, 2 ** 31), "refuse": False}
    b.update(behaviour)
    return b


class FakeDevice:
    """What BleakScanner returns for a node that was found."""

    def __init__(self, name):
        """
        Parameters:
            name (str): the node's BLE name
        """
        self.name = name


class FakeScanner:
    """Stands in for bleak.BleakScanner."""

    @staticmethod
    async def find_device_by_name(name, timeout=15):
        """
        Finds a simulated node by name.

        Parameters:
            name (str): node name, timeout (float): ignored
        Returns:
            FakeDevice, or None if no such node. Raises if Bluetooth is "off".
        """
        if RUN["bluetooth_off"]:
            raise RuntimeError("Bluetooth device is turned off")
        return FakeDevice(name) if name in NODES else None


class FakeClient:
    """Stands in for bleak.BleakClient: one connection to a simulated node."""

    armed = False # the stop / close timers are set once per run

    def __init__(self, device, disconnected_callback=None):
        """
        Parameters:
            device (FakeDevice): the node to connect to
            disconnected_callback (function): called when the connection drops
        """
        self.name = device.name
        self.b = NODES[device.name]
        self.on_disconnect = disconnected_callback
        self.tasks = []
        self.mtu_size = 247

    async def connect(self):
        """
        Connects. The first connection also sets the timers that stand in for the
        user pressing Ctrl+C or closing the plot window.

        Parameters:
            none
        Returns:
            nothing. Raises if the node is set to refuse.
        """
        if self.b["refuse"]:
            raise RuntimeError("connection timed out")
        if not FakeClient.armed:
            FakeClient.armed = True
            loop = asyncio.get_running_loop()
            recording = asyncio.current_task() # imu_ble.record(), the task Ctrl+C would cancel
            if RUN["stop_after"] and recording is not None:
                loop.call_later(RUN["stop_after"], recording.cancel) # like Ctrl+C
            if RUN["close_plot_after"]:
                loop.call_later(RUN["close_plot_after"], plt.close, "all") # like closing the window

    async def start_notify(self, uuid, handler):
        """
        Starts the node sending samples (or sends one battery reading).

        Parameters:
            uuid (str): which characteristic
            handler (function): imu_ble.py's handler for it
        Returns:
            nothing
        """
        if uuid == imu_ble.DATA_UUID:
            self.tasks.append(asyncio.create_task(self.send_samples(handler)))
        else:
            handler(None, struct.pack("<H", 4100)) # 4.1 V

    async def send_samples(self, handler):
        """
        Sends 5 samples per message at 100 Hz on the node's own clock, in the same
        byte format as xiao_ble.ino, behaving as set up in node().

        Parameters:
            handler (function): imu_ble.py's data handler
        Returns:
            nothing (runs until the node drops or the run ends)
        """
        b = self.b
        start = time.perf_counter()
        n = 0
        messages = 0
        while True:
            await asyncio.sleep(0.005)
            t = time.perf_counter() - start
            if b["drop_at"] is not None and t >= b["drop_at"]:
                if self.on_disconnect:
                    self.on_disconnect(self) # battery out, cable loose, out of range
                return
            if b["stall_at"] is not None and t >= b["stall_at"]:
                continue # program frozen, link still up: nothing is sent
            if n + 5 > int(t * 100): # the next 5 samples aren't due yet
                continue
            message = bytearray(struct.pack("<I", n))
            for k in range(5):
                ts = (n + k) / 100 # sample time on the node (s)
                az = 2049 + random.randint(-8, 8) # about 1 g with a little noise
                ax = 3 + random.randint(-3, 3)
                gx = random.randint(-2, 2)
                if b["frozen"] and b["frozen"][0] <= ts < b["frozen"][1]:
                    az, ax, gx = 2049, 3, 0 # stuck: exactly the same every sample
                if any(abs(ts - tap) < 0.006 for tap in b["taps"]):
                    az = 8000 # a knock, about 3.9 g
                t_us = (b["clock_start_us"] + (n + k) * 10000) % 2 ** 32
                message += struct.pack("<I6h", t_us, ax, -2, az, gx, 0, -1)
            n += 5
            messages += 1
            if b["lose_every"] and messages % b["lose_every"] == 0:
                continue # this message was lost on the radio
            handler(None, bytes(message))

    async def disconnect(self):
        """
        Disconnects on purpose. Real Bluetooth stacks also call the disconnect
        callback in this case, so the fake does too.

        Parameters:
            none
        Returns:
            nothing
        """
        for task in self.tasks:
            task.cancel()
        if self.on_disconnect:
            self.on_disconnect(self)


# Helpers

@pytest.fixture(autouse=True)
def simulated_bluetooth(monkeypatch, tmp_path):
    """
    Runs every test in its own empty folder with the simulated nodes instead of real Bluetooth.

    Parameters:
        monkeypatch, tmp_path: provided by pytest
    Returns:
        nothing
    """
    monkeypatch.setattr(imu_ble, "BleakScanner", FakeScanner)
    monkeypatch.setattr(imu_ble, "BleakClient", FakeClient)
    monkeypatch.chdir(tmp_path)
    NODES.clear()
    RUN.update(stop_after=None, close_plot_after=None, bluetooth_off=False)
    FakeClient.armed = False


def run(nodes, args=(), stop_after=None, close_plot_after=None):
    """
    Runs imu_ble.py's main() against simulated nodes.

    Parameters:
        nodes (dict): node name -> node() behaviour
        args (list of str): command-line options, e.g. ["--taps"]
        stop_after (float or None): seconds until "Ctrl+C"
        close_plot_after (float or None): seconds until the plot window is "closed"
    Returns:
        Path of the run folder
    """
    NODES.update(nodes)
    RUN.update(stop_after=stop_after, close_plot_after=close_plot_after)
    sys.argv = ["imu_ble.py", "--sensors", *nodes, *args]
    imu_ble.main()
    return sorted(Path("runs").iterdir())[-1]


def results(folder):
    """
    Reads the pass/fail table from a run's report.md.

    Parameters:
        folder (Path): the run folder
    Returns:
        dict: requirement name -> {"values": [measured...], "result": "PASS"/"FAIL"/"n/a"}
    """
    table = {}
    for line in (folder / "report.md").read_text().splitlines():
        cells = [c.strip() for c in line.strip("|").split("|")]
        if len(cells) >= 4 and cells[-1] in ("PASS", "FAIL", "n/a"):
            table[cells[0]] = {"values": cells[1:-2], "result": cells[-1]}
    return table


def row(table, start):
    """
    Finds one row of the results table by the start of its name.

    Parameters:
        table (dict): from results()
        start (str): e.g. "R8" or "Sensor health"
    Returns:
        dict: that row
    """
    return next(v for k, v in table.items() if k.startswith(start))


def rate_hz(table, sensor_index=0):
    """
    The measured sampling rate of one sensor, as a number.

    Parameters:
        table (dict): from results()
        sensor_index (int): 0 for the first sensor
    Returns:
        float: Hz
    """
    return float(row(table, "R5 Sampling rate")["values"][sensor_index].split()[0])


# Normal use

def test_normal_run_passes():
    """Two healthy sensors, stopped by hand: every check passes and everything is saved."""
    folder = run({"IMU-1": node(), "IMU-2": node()}, stop_after=4)
    table = results(folder)
    for requirement in ("R5 Regularity", "Missed samples", "R10", "R11", "R17", "Sensor health"):
        assert row(table, requirement)["result"] == "PASS", requirement
    assert row(table, "R8")["result"] == "n/a" # no tap test in this run
    # The simulated nodes run on the test computer's timer and send in small bursts, so over
    # a 4 s test the rate wobbles a few Hz. Real runs last minutes, where it evens out.
    assert 95 <= rate_hz(table, 0) <= 105 and 95 <= rate_hz(table, 1) <= 105
    report = (folder / "report.md").read_text()
    assert "stopped by hand" in report
    assert "## Wheelchair metrics" in report # IMU-1 = frame, IMU-2 = wheel by default
    for name in ("samples_IMU-1.csv", "samples_IMU-2.csv", "battery_IMU-1.csv",
                 "fig_signals.png", "fig_intervals.png", "fig_metrics.png", "metrics_timeline.csv"):
        assert (folder / name).exists(), name


def test_no_metrics_when_both_sensors_on_frame():
    """--no-metrics (CFP: both sensors on the frame) leaves the metrics section out."""
    folder = run({"IMU-1": node(), "IMU-2": node()}, ["--no-metrics"], stop_after=3)
    assert "## Wheelchair metrics" not in (folder / "report.md").read_text()


def test_closing_the_plot_window_stops_and_saves():
    """Closing the live plot ends the run like Ctrl+C does."""
    folder = run({"IMU-1": node()}, close_plot_after=2.5)
    table = results(folder)
    assert row(table, "Sensor health")["result"] == "PASS"
    assert "stopped by hand" in (folder / "report.md").read_text()


def test_csv_is_written_during_the_recording():
    """The CSVs grow while recording (so metrics.py --live can follow them), not only at the end."""
    sizes = []

    async def watch():
        """Notes how many rows samples_IMU-1.csv has, twice while recording."""
        for _ in range(2):
            await asyncio.sleep(1.2)
            csv_file = next(Path("runs").iterdir()) / "samples_IMU-1.csv"
            sizes.append(len(csv_file.read_text().splitlines()))

    original = FakeClient.connect

    async def connect_and_watch(self):
        """Connects as normal, and starts watching the CSV once."""
        await original(self)
        asyncio.get_running_loop().create_task(watch())

    FakeClient.connect = connect_and_watch
    try:
        run({"IMU-1": node()}, stop_after=3)
    finally:
        FakeClient.connect = original
    assert len(sizes) == 2 and 1 < sizes[0] < sizes[1] # rows were already there, and kept coming


def test_metrics_live_runs_in_parallel():
    """metrics.py --live in a second process follows the recording and stops when it ends."""
    env = {**os.environ, "MPLBACKEND": "Agg"}
    live = subprocess.Popen([sys.executable, str(HERE / "metrics.py"), "--live"],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env)
    try:
        run({"IMU-1": node(), "IMU-2": node()}, stop_after=5)
        output, _ = live.communicate(timeout=30)
    finally:
        live.kill()
    assert "Following runs/" in output
    assert "imu_ble.py finished" in output


def test_node_clock_rolling_over():
    """The node clock goes back to 0 after ~71.6 min; a run across that moment is still regular."""
    folder = run({"IMU-1": node(clock_start_us=2 ** 32 - 1_000_000)}, stop_after=3) # rolls over at 1 s
    table = results(folder)
    assert row(table, "R5 Regularity")["result"] == "PASS"
    assert row(table, "Missed samples")["result"] == "PASS"


# Tap test (R8)

def test_tap_test_matches_every_knock():
    """Both sensors knocked together 6 times: all 6 matched and R8 passes."""
    knocks = [1.5 + 0.6 * i for i in range(6)]
    folder = run({"IMU-1": node(taps=knocks), "IMU-2": node(taps=knocks)}, ["--taps"], stop_after=5.5)
    r8 = row(results(folder), "R8")
    assert r8["result"] == "PASS"
    assert "worst of 6 knocks" in next(k for k in results(folder) if k.startswith("R8"))
    assert (folder / "fig_tap.png").exists()


# Failures during a run

def test_sensor_drops_out_midway():
    """IMU-2 disconnects (battery, loose cable, out of range): Sensor health fails, the rest is still measured."""
    folder = run({"IMU-1": node(), "IMU-2": node(drop_at=1.5)}, ["--no-metrics"], stop_after=4)
    table = results(folder)
    health = row(table, "Sensor health")
    assert health["result"] == "FAIL" and "IMU-2 disconnected" in health["values"][0]
    assert row(table, "R10")["result"] == "PASS" # old data from the dropped sensor isn't counted
    assert row(table, "R17")["result"] == "PASS" # what did arrive is saved


def test_every_sensor_drops_out_stops_by_itself():
    """The only sensor dies and nobody presses Ctrl+C: the run stops and saves by itself."""
    folder = run({"IMU-1": node(drop_at=1.5)}) # no stop_after: it has to stop on its own
    assert "stopped by itself" in (folder / "report.md").read_text()
    assert row(results(folder), "Sensor health")["result"] == "FAIL"


def test_node_freezes_but_stays_connected():
    """IMU-2's program freezes but its Bluetooth link stays up: caught as a stall."""
    folder = run({"IMU-1": node(), "IMU-2": node(stall_at=1.5)}, ["--no-metrics"], stop_after=4)
    table = results(folder)
    health = row(table, "Sensor health")
    assert health["result"] == "FAIL" and "IMU-2 stopped sending" in health["values"][0]
    assert row(table, "R10")["result"] == "PASS"


def test_stuck_sensor_values():
    """IMU-1 sends exactly the same values for 1 s: caught as stuck data."""
    folder = run({"IMU-1": node(frozen=(1.0, 2.0))}, stop_after=3)
    health = row(results(folder), "Sensor health")
    assert health["result"] == "FAIL" and "values stuck" in health["values"][0]


def test_messages_lost_on_the_radio():
    """Every 10th Bluetooth message is lost: about 10% missed samples, over the 1% limit."""
    folder = run({"IMU-1": node(lose_every=10)}, stop_after=3)
    missed = row(results(folder), "Missed samples")
    assert missed["result"] == "FAIL"
    assert 8 <= float(missed["values"][0].rstrip("%")) <= 12


# Failures before recording starts

def test_sensor_not_found():
    """A sensor that isn't on (or has the wrong name): clear message, no empty run folder."""
    NODES.update({"IMU-1": node()})
    sys.argv = ["imu_ble.py", "--sensors", "IMU-1", "IMU-9"]
    with pytest.raises(SystemExit, match="Couldn't find IMU-9"):
        imu_ble.main()
    assert not any(Path("runs").iterdir())


def test_sensor_found_but_wont_connect():
    """Found but the connection fails: clear message, no empty run folder."""
    NODES.update({"IMU-1": node(), "IMU-2": node(refuse=True)})
    sys.argv = ["imu_ble.py"]
    with pytest.raises(SystemExit, match="couldn't connect"):
        imu_ble.main()
    assert not any(Path("runs").iterdir())


def test_bluetooth_off():
    """Bluetooth off or not allowed on the laptop: clear message instead of a crash."""
    RUN["bluetooth_off"] = True
    NODES.update({"IMU-1": node()})
    sys.argv = ["imu_ble.py", "--sensors", "IMU-1"]
    with pytest.raises(SystemExit, match="Is Bluetooth on"):
        imu_ble.main()


# Single functions

def test_csv_check_catches_a_missing_row(tmp_path):
    """check_csv() (R17) passes a complete file and fails one with a row missing."""
    path = tmp_path / "samples.csv"
    stream = imu_ble.new_stream("IMU-1")
    stream["rows"] = [[0.01 * i, 10000 * i, i, 1, 2, 2049, 0, 0, 0] for i in range(20)]
    _, t_node, _, t_aligned = imu_ble.analyze(stream["rows"], [])
    imu_ble.save_csv(stream, t_node, t_aligned, path)
    assert imu_ble.check_csv(path, 20)
    path.write_text("\n".join(path.read_text().splitlines()[:-1]) + "\n")
    assert not imu_ble.check_csv(path, 20)


def test_broken_message_is_ignored():
    """parse_packet() rejects a message of the wrong length instead of reading garbage."""
    good = struct.pack("<I", 7) + struct.pack("<I6h", 1000, 1, 2, 3, 4, 5, 6)
    assert imu_ble.parse_packet(good) == [[1000, 7, 1, 2, 3, 4, 5, 6]]
    assert imu_ble.parse_packet(good[:-3]) == []
