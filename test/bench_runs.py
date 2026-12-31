#!/usr/bin/env python3
"""Stress-test saving runs with raw data, with the real playback_publisher and mslam (Linux only).

  uv run --project client python test/bench_runs.py --recording /dev/shm/living-room-camera_2026-12-31_12-35-58.pbscan \\
      --config config/mslam.jsonc --bin build/gcc --dir /mnt/sd/bench

mslam runs in --dir, a folder on the disk to test that has no "runs" folder yet. Keep the recording off that disk, for
example in /dev/shm: a LiDAR does not read from it either. Ports 50051 and 50052 must be free. What the two programs
print is kept in memory and appended to their logs in --dir after they have ended, because mslam waits for whoever
reads its log. Scenarios (all but `full` by default):

  plain   a run of --seconds without raw data, the baseline
  raw     the same with raw data (--repeat N: plain and raw take turns)
  fast    raw data at 2, 4 and 8 times real speed
  busy    raw data while other processes keep the disk busy
  cycles  --cycles short runs in one mslam
  kill    --kills times SIGKILL during a run, on a busy disk
  full    a run that fills the disk; give it a small one

Lost samples are entries of the source missing between the first and the last one of their kind in the recorded
file. "rep" are those the run reports, "silent" the others, mostly dropped by the sensor server before mslam saw
them. Exit status 1 if a run that should be saved is not, a check of its raw data fails, or samples are lost at real
speed without the run saying so.
"""

import argparse
import bisect
import contextlib
import hashlib
import json
import math
import os
import random
import re
import shutil
import signal
import socket
import statistics
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "client"))

import grpc  # noqa: E402
from proto_gen import lidar_pb2, slam_pb2, slam_pb2_grpc  # noqa: E402

KINDS = {0x0A: "scan", 0x12: "imu", 0x1A: "camera"}  # the first byte of a RecordingEntry
TOLERANCE_S = 0.5  # of recording time, at the start and at the end of a run
COLUMNS = (
    "run:10 seconds:7 scans:6 dropped:7 upd50:6 upd95:6 updmax:7 cores:5 rss_mb:6 raw_mb:7 mb_s:6 "
    "lost_s/i/c:11 rep:5 silent:6 stall_s:7 save_s:6 temp_c:6"
)
# Keeps the disk busy: 1 MB blocks in a stream that starts again at 512 MB, or synced 4 KB writes at random.
WRITER = """
import os, random, sys
fd = os.open(sys.argv[1], os.O_WRONLY | os.O_CREAT, 0o644)
block = os.urandom(1 << 20)
while sys.argv[2] == "stream":
    for i in range(512):
        os.pwrite(fd, block, i << 20)
os.ftruncate(fd, 64 << 20)
while True:
    os.pwrite(fd, block[:4096], random.randrange(16384) * 4096)
    os.fsync(fd)
"""


class BenchError(Exception):
    pass


def wait_for(what, predicate, timeout=60.0, alive=()):
    deadline = time.monotonic() + timeout
    while not (value := predicate()):
        if ended := [p for p in alive if p.poll() is not None]:
            raise BenchError(f"{ended[0].args[0]} ended with status {ended[0].returncode} while waiting for {what}")
        if time.monotonic() > deadline:
            raise BenchError(f"timeout waiting for {what}")
        time.sleep(0.02)
    return value


class Log(threading.Thread):
    """Reads what a process prints as fast as it comes, so that the process never waits."""

    def __init__(self, pipe):
        super().__init__(daemon=True)
        self.pipe, self.data = pipe, bytearray()
        self.start()

    def run(self):
        while chunk := os.read(self.pipe.fileno(), 1 << 16):
            self.data += chunk

    def text(self):
        return self.data.decode(errors="replace")


@contextlib.contextmanager
def child(command, log=None, cwd=None, stop=signal.SIGTERM):
    """A process in a session of its own: Ctrl-C reaches only this script, which then ends it. With `log`, its
    output is in `process.log`, and is appended to that file once it has ended."""
    out, err = (subprocess.PIPE, subprocess.STDOUT) if log else (subprocess.DEVNULL, None)
    process = subprocess.Popen(command, cwd=cwd, stdin=subprocess.PIPE, stdout=out, stderr=err, start_new_session=True)
    process.log = Log(process.stdout) if log else None
    try:
        yield process
    finally:
        process.send_signal(stop)  # nothing to a process that has ended
        try:
            process.wait(timeout=60)
        finally:
            process.kill()
            process.wait()
            process.stdin.close()
            if log:
                process.log.join()
                process.stdout.close()
                append(log, process.log.data)


def append(path, data):
    """A log onto the disk under test; into the temporary folder if `full` left no room there."""
    try:
        with open(path, "ab") as file:
            file.write(data)
    except OSError as error:
        spare = Path(tempfile.gettempdir()) / f"bench_runs_{path.name}"
        print(f"cannot write {path}: {error.strerror}; it goes to {spare}")
        with open(spare, "ab") as file:
            file.write(data)


@contextlib.contextmanager
def busy_disk(folder):
    paths = {kind: folder / f"busy_{kind}.tmp" for kind in ("stream", "random")}
    try:
        with contextlib.ExitStack() as stack:
            for kind, path in paths.items():
                command = [sys.executable, "-c", WRITER, str(path), kind]
                stack.enter_context(child(command, stop=signal.SIGKILL))
            time.sleep(1.0)
            yield
    finally:
        for path in paths.values():
            path.unlink(missing_ok=True)


def entries(path):
    """The whole entries of a .pbscan, as (kind, digest, bytes)."""
    left = path.stat().st_size
    with open(path, "rb") as file:
        while left >= 8 and 0 < (size := int.from_bytes(file.read(8), "little")) <= left - 8:
            data = file.read(size)
            left -= 8 + size
            yield KINDS.get(data[0], "unknown"), hashlib.blake2b(data, digest_size=8).digest(), data


class Source:
    def __init__(self, path):
        self.index = {}  # digest -> (kind, number among its kind)
        self.stamps = []  # of the scans, in s
        counts = dict.fromkeys(KINDS.values(), 0)
        for kind, digest, data in entries(path):
            if kind == "scan":  # after the tag, a varint length and then the PointCloud3
                start = next(i for i in range(1, 11) if data[i] < 0x80) + 1
                self.stamps.append(lidar_pb2.PointCloud3.FromString(data[start:]).header.timestamp * 1e-9)
            self.index[digest] = (kind, counts[kind])
            counts[kind] += 1
        if not self.stamps:
            raise SystemExit(f"{path} has no scans")
        self.stamps = [stamp - self.stamps[0] for stamp in self.stamps]
        self.seconds = self.stamps[-1]

    def check(self, path):
        """A recorded file: the bytes after its last whole entry, unknown entries, the scans and the lost samples."""
        found = {kind: set() for kind in KINDS.values()}
        unknown, cut = 0, path.stat().st_size
        for _, digest, data in entries(path):
            cut -= 8 + len(data)
            if digest in self.index:
                kind, number = self.index[digest]
                found[kind].add(number)
            else:
                unknown += 1
        lost = {kind: max(n) - min(n) + 1 - len(n) if n else 0 for kind, n in found.items()}
        return cut, unknown, found["scan"], lost


def said(status):
    """The lost samples of the raw data that the run reports."""
    return sum(int(n) for n in re.findall(r"(\d+) (?:samples|camera frames) of the raw data", status.message))


class Monitor(threading.Thread):
    """Watches the growth of the raw data and the CPU's temperature."""

    def __init__(self, recording):
        super().__init__(daemon=True)
        self.recording, self.stall, self.temperature = recording, 0.0, None
        self.size, self.grown = 0, time.monotonic()
        self.done = threading.Event()
        self.start()

    def run(self):
        while not self.done.wait(0.05):
            with contextlib.suppress(OSError, ValueError):
                degrees = int(Path("/sys/class/thermal/thermal_zone0/temp").read_text()) / 1000
                self.temperature = max(degrees, self.temperature or degrees)
            with contextlib.suppress(OSError):
                if (size := self.recording.stat().st_size) != self.size:
                    if self.size:
                        self.stall = max(self.stall, time.monotonic() - self.grown)
                    self.size, self.grown = size, time.monotonic()

    def finish(self, playing):
        """`playing`: data still arrives, so the gap up to now counts too."""
        self.done.set()
        self.join()
        if playing and self.size:
            self.stall = max(self.stall, time.monotonic() - self.grown)


def view(session):
    """Reads what the viewer reads, and throws it away, as long as the session lasts."""
    stub, done = session.stub, threading.Event()
    session.stack.callback(done.set)
    graph = stub.GetStatus(slam_pb2.Empty(), timeout=10).strategy == slam_pb2.SLAM_STRATEGY_POSE_GRAPH

    def read(rpc, request, pause=0.0):
        while not done.wait(pause):
            try:
                reply = rpc(request)
                for _ in [] if pause else reply:
                    pass
            except grpc.RpcError, ValueError:  # the server went away, or the channel is closed
                done.wait(0.2)

    map_stream = (
        (stub.StreamKeyframes, slam_pb2.KeyframeStreamRequest())
        if graph
        else (stub.StreamMap, slam_pb2.MapStreamRequest())
    )
    poll = (stub.GetStatus, slam_pb2.Empty(), 1.0)
    for call in (map_stream, (stub.GetTransformedScan, slam_pb2.Empty()), (stub.GetPose, slam_pb2.Empty()), poll):
        threading.Thread(target=read, args=call, daemon=True).start()


class Session:
    """A paused playback_publisher and an mslam connected to it."""

    def __init__(self, bench, speed=1.0):
        self.dir, self.args, self.speed = bench.dir, bench.args, speed

    def __enter__(self):
        for port in (50051, 50052):
            with socket.socket() as probe:
                if probe.connect_ex(("127.0.0.1", port)) == 0:
                    raise BenchError(f"port {port} is taken")
        self.stack = contextlib.ExitStack()
        try:
            binary, args = self.args.bin, self.args
            publisher = [str(binary / "playback_publisher"), "-f", str(args.recording), "-s", str(self.speed)]
            self.publisher = self.stack.enter_context(child(publisher, self.dir / "playback_publisher.log"))
            mslam = [str(binary / "mslam"), "-c", str(args.config)]
            self.mslam = self.stack.enter_context(child(mslam, self.dir / "mslam.log", cwd=self.dir))
            channel = grpc.insecure_channel("127.0.0.1:50052", options=[("grpc.max_receive_message_length", -1)])
            self.stack.callback(channel.close)
            self.stub = slam_pb2_grpc.SlamServiceStub(channel)
            self.wait("mslam's server", grpc.channel_ready_future(channel).done)
            for name in ("Lidar", "IMU"):
                line = f"Start {name} stream"
                self.wait(line, lambda: line in self.publisher.log.text())
            time.sleep(0.3)  # the camera relay
        except BaseException:
            self.stack.close()
            raise
        return self

    def __exit__(self, *exception):
        self.stack.close()

    def wait(self, what, predicate, timeout=60.0):
        return wait_for(what, predicate, timeout, alive=(self.mslam, self.publisher))

    def key(self, keys):
        self.publisher.stdin.write(keys)
        self.publisher.stdin.flush()

    def finished(self):
        return "Recording finished" in self.publisher.log.text()

    def status(self):
        return self.stub.GetStatus(slam_pb2.Empty(), timeout=60).run

    def start(self, raw_data, prefix):
        """Starts a run; returns its folder and the seconds Start took."""
        began = time.monotonic()
        self.stub.Start(slam_pb2.StartRequest(raw_data=raw_data, prefix=prefix), timeout=60)
        seconds = time.monotonic() - began
        return self.dir / "runs" / self.status().folder, seconds

    def stop(self):
        """Stops the run; returns its status and the seconds until it was there."""
        began = time.monotonic()
        self.stub.Stop(slam_pb2.Empty(), timeout=60)
        ends = (slam_pb2.RUN_STATE_SAVED, slam_pb2.RUN_STATE_FAILED)
        run = self.wait("the end of the run", lambda: (r := self.status()).state in ends and r, timeout=900)
        return run, time.monotonic() - began

    def usage(self):
        """Of mslam: CPU seconds, RSS and its peak in MB, threads, open files."""
        proc = Path(f"/proc/{self.mslam.pid}")
        times = (proc / "stat").read_text().rpartition(")")[2].split()
        fields = dict(line.split(":", 1) for line in (proc / "status").read_text().splitlines())
        return {
            "cpu_s": (int(times[11]) + int(times[12])) / os.sysconf("SC_CLK_TCK"),
            "rss_mb": int(fields["VmRSS"].split()[0]) / 1024,
            "peak_mb": int(fields["VmHWM"].split()[0]) / 1024,
            "threads": int(fields["Threads"]),
            "files": len(os.listdir(proc / "fd")),
        }


def size_of(path):
    return path.stat().st_size if path.exists() else 0


def spread(values):
    """Median, 95 % and maximum."""
    ordered = sorted(values) or [None]
    return [statistics.median(ordered) if values else None, ordered[math.ceil(0.95 * len(ordered)) - 1], ordered[-1]]


class Bench:
    def __init__(self, args):
        self.args, self.dir = args, args.dir
        self.source = Source(args.recording)
        self.failures = []
        columns = [c.split(":") for c in COLUMNS.split()]
        self.columns = [(key, int(width)) for key, width in columns]
        self.header = " ".join(f"{key:>{width}}" for key, width in self.columns)

    def fail(self, name, reason):
        self.failures.append(name)
        print(f"FAILED {name}: {reason}", flush=True)

    def report(self, figures):
        if self.args.json:
            with open(self.args.json, "a") as file:
                file.write(json.dumps(figures) + "\n")

    def row(self, figures):
        if self.header:
            print(self.header, flush=True)
            self.header = None
        cells = []
        for key, width in self.columns:
            value = figures.get(key)
            text = "-" if value is None else f"{value:.1f}" if isinstance(value, float) else str(value)
            cells.append(f"{text:>{width}}")
        print(" ".join(cells), flush=True)
        self.report(figures)

    def check_run(self, name, folder, status, expected_s, from_start=True):
        """A run after its Stop: returns the counts of run.json and what Source.check() says of the raw data."""
        if status.state != slam_pb2.RUN_STATE_SAVED:
            self.fail(name, f"the run was not saved: {status.message}")
        counts = {}
        try:
            counts = json.loads((folder / "run.json").read_text())["counts"]
            needed = ["config.jsonc", "trajectory.tum", "map.ply"]
            needed += ["keyframes.csv", "edges.csv", "keyframes"] if counts["keyframes"] else []
            needed += ["images"] if counts["images"] else []
            if absent := [f for f in needed if not (folder / f).exists()]:
                self.fail(name, f"the run folder has no {', '.join(absent)}")
        except (OSError, ValueError, KeyError) as error:
            self.fail(name, f"no usable run.json: {error}")
        recording = folder / "recording.pbscan"
        if not (status.raw_data and recording.exists()):
            if status.raw_data:
                self.fail(name, "no recording.pbscan")
            return counts, None
        check = self.source.check(recording)
        cut, unknown, scans, _ = check
        if cut:
            self.fail(name, f"recording.pbscan ends within an entry ({cut} bytes)")
        if unknown:
            self.fail(name, f"{unknown} entries of recording.pbscan are not in the source")
        if expected_s is not None:  # no fewer scans than the time from the first scan to Stop asks for
            expected = bisect.bisect_right(self.source.stamps, expected_s - TOLERANCE_S)
            first, last = (min(scans), max(scans)) if scans else (0, -1)
            covered = last + 1 if from_start else last - first + 1
            late = from_start and first > bisect.bisect_right(self.source.stamps, TOLERANCE_S)
            if covered < expected or late:
                self.fail(name, f"raw data has scans {first} to {last}, the run asks for {expected}")
        return counts, check

    def silent_loss(self, name, lost, status, real_speed):
        silent = max(0, sum(lost.values()) - said(status))
        if silent and real_speed:
            self.fail(name, f"{silent} samples lost at real speed without the run saying so")
        return silent

    def run(self, scenario, label, speed=1.0):
        """One run from a fresh mslam: the scenarios plain, raw, fast, busy and full."""
        raw_data, full = scenario != "plain", scenario == "full"
        with Session(self, speed) as session:
            view(session)
            cpu, began, log = session.usage()["cpu_s"], time.monotonic(), session.mslam.log
            folder, _ = session.start(raw_data, scenario)
            session.wait("the run's loop", lambda: "SLAM processing started" in log.text())
            time.sleep(0.1)
            monitor = Monitor(folder / "recording.pbscan")
            session.key(b" ")
            played = time.monotonic()
            if full:
                session.wait(
                    "the disk to fill",
                    lambda: "; the recording ends here" in log.text() or session.finished(),
                    timeout=self.source.seconds + 60,
                )
                if session.finished():
                    self.fail(label, "the recording ended before the disk was full")
                time.sleep(3.0)
            else:
                while time.monotonic() - played < self.args.seconds and not session.finished():
                    time.sleep(0.02)
                if session.finished():  # what is under way still arrives
                    time.sleep(0.5)
                    session.wait("the last data", lambda: time.monotonic() - monitor.grown > 1.0, timeout=600)
            if session.status().state != slam_pb2.RUN_STATE_RUNNING:
                self.fail(label, "the run did not go on until Stop")
            ended = session.finished()
            monitor.finish(playing=not ended)
            stopped = time.monotonic()
            status, save_s = session.stop()
            usage = session.usage()
            figures = {
                "run": label,
                "seconds": (monitor.grown if ended and raw_data else stopped) - played,
                "cores": (usage["cpu_s"] - cpu) / (time.monotonic() - began),
                "rss_mb": usage["peak_mb"],
                "save_s": save_s,
                "temp_c": monitor.temperature,
            }
            if full:
                counts, check = {}, self.check_full(label, session, folder, status)
            else:
                expected_s = min(stopped - played, self.source.seconds) if speed == 1 else None
                counts, check = self.check_run(label, folder, status, expected_s)
        text = log.text()
        updates = [float(v) for v in re.findall(r"Slam::Update elapsed: ([\d.]+) ms", text)]
        drops = re.findall(r"\((\d+) in total\)", text)
        figures["dropped"] = int(drops[-1]) if drops else 0
        figures["upd50"], figures["upd95"], figures["updmax"] = spread(updates)
        figures["scans"] = counts.get("poses", len(updates))
        if check:
            size = (folder / "recording.pbscan").stat().st_size / 1e6
            figures |= {"raw_mb": size, "mb_s": size / (monitor.grown - played), "stall_s": monitor.stall}
            figures |= {"lost_s/i/c": "/".join(str(n) for n in check[3].values()), "rep": said(status)}
            figures["silent"] = self.silent_loss(label, check[3], status, real_speed=scenario == "raw")
        self.row(figures)

    def check_full(self, name, session, folder, status):
        print(f"{name}: {slam_pb2.RunState.Name(status.state)}: {status.message}")
        if not status.message:
            self.fail(name, "Stop did not report the full disk")
        recording = folder / "recording.pbscan"
        check = self.source.check(recording) if recording.exists() else None
        if not check:
            self.fail(name, "the raw data is gone")
        elif check[1]:
            self.fail(name, f"raw data has {check[1]} unknown entries")
        try:
            session.start(False, "after_full")
            time.sleep(1.0)
            session.stop()
        except grpc.RpcError as error:
            self.fail(name, f"mslam takes no Start after the disk was full: {error.details()}")
        return check

    def cycles(self):
        rng, total = random.Random(1), self.args.cycles
        start_s, save_s, saved, reported, silent, early = [], [], 0, 0, 0, None
        with Session(self) as session:
            session.key(b" ")
            played = time.monotonic()
            for cycle in range(total):
                name, failures = f"cycles[{cycle}]", len(self.failures)
                if time.monotonic() - played > self.source.seconds - 10:  # rewind before the recording ends
                    session.key(b"r")
                    time.sleep(0.3)
                    session.key(b" ")
                    played = time.monotonic()
                folder, seconds = session.start(True, "cycles")
                start_s.append(seconds)
                session.wait("raw data", lambda: size_of(folder / "recording.pbscan"))
                first = time.monotonic()
                time.sleep(rng.uniform(0.2, 3.0))
                stopped = time.monotonic()
                status, seconds = session.stop()
                save_s.append(seconds)
                _, check = self.check_run(name, folder, status, stopped - first, from_start=False)
                saved += status.state == slam_pb2.RUN_STATE_SAVED
                if check:
                    reported += said(status)
                    silent += self.silent_loss(name, check[3], status, real_speed=True)
                if len(self.failures) == failures:  # a folder that failed a check is kept
                    shutil.rmtree(folder)
                if cycle == min(4, total - 1):
                    early = session.usage()
            late = session.usage()
        start, save = spread(start_s), spread(save_s)
        times = " | ".join(
            f"{title} median/95%/max {'/'.join(f'{v:.3f}' for v in values)} s"
            for title, values in (("Start", start), ("Stop to SAVED", save))
        )
        print(f"cycles: {saved}/{total} saved | {times} | lost {reported} reported, {silent} silent")
        for when, use in (("after 5 runs", early), ("at the end", late)):
            print(f"cycles: mslam {when}: {use['rss_mb']:.0f} MB, {use['threads']} threads, {use['files']} files")
        figures = {"run": "cycles", "runs": total, "saved": saved, "start_s": start, "save_s": save}
        self.report(figures | {"lost_reported": reported, "lost_silent": silent, "early": early, "late": late})

    def kill(self):
        rng = random.Random(2)
        with busy_disk(self.dir):
            for number in range(self.args.kills):
                name, seconds = f"kill[{number}]", rng.uniform(2.0, 5.0)
                with Session(self) as session:
                    folder, _ = session.start(True, "kill")
                    session.key(b" ")
                    time.sleep(seconds)
                    session.mslam.kill()
                    session.mslam.wait()
                recording = folder / "recording.pbscan"
                if not recording.exists():
                    self.fail(name, "no recording.pbscan is left")
                    continue
                cut, unknown, scans, lost = self.source.check(recording)
                size = recording.stat().st_size / 1e6
                end = f"cut: {cut} bytes after the last whole entry" if cut else "ends at a whole entry"
                print(f"{name}: killed after {seconds:.1f} s, {size:.1f} MB, {len(scans)} scans, {end}", flush=True)
                figures = {"run": name, "seconds": seconds, "raw_mb": size, "scans_in_file": len(scans)}
                self.report(figures | {"cut_bytes": cut, "unknown": unknown, "lost": lost})
                if unknown:
                    self.fail(name, f"{unknown} whole entries are not in the source")
                else:
                    shutil.rmtree(folder)

    def guarded(self, name, action, *args):
        try:
            action(*args)
        except (BenchError, grpc.RpcError, subprocess.TimeoutExpired, OSError) as error:
            self.fail(name, error.details() if isinstance(error, grpc.RpcError) else str(error))

    def scenario(self, name):
        if name == "fast":
            for speed in (2, 4, 8):
                label = f"fast x{speed}"
                self.guarded(label, self.run, name, label, speed)
        elif name == "busy":
            with busy_disk(self.dir):
                self.guarded(name, self.run, name, name)
        elif name in ("cycles", "kill"):
            self.guarded(name, getattr(self, name))
        else:
            self.guarded(name, self.run, name, name)


def main():
    names = ["plain", "raw", "fast", "busy", "cycles", "kill"]
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("scenarios", nargs="*", metavar="scenario", help=f"{', '.join(names)} or full")
    parser.add_argument("--recording", type=Path, required=True)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--bin", type=Path, required=True, help="folder of mslam and playback_publisher")
    parser.add_argument("--dir", type=Path, required=True, help="folder on the disk to test")
    parser.add_argument("--seconds", type=float, default=60)
    parser.add_argument("--cycles", type=int, default=40)
    parser.add_argument("--kills", type=int, default=20)
    parser.add_argument("--repeat", type=int, default=1)
    parser.add_argument("--json", type=Path)
    args = parser.parse_args()
    chosen = args.scenarios or names
    if unknown := set(chosen) - {*names, "full"}:
        parser.error(f"unknown scenario: {', '.join(unknown)}")
    args.recording, args.config = args.recording.resolve(), args.config.resolve()
    args.bin, args.dir = args.bin.resolve(), args.dir.resolve()
    args.dir.mkdir(parents=True, exist_ok=True)
    if (args.dir / "runs").exists():
        parser.error(f"{args.dir} already has a runs folder")
    signal.signal(signal.SIGTERM, lambda *_: sys.exit("terminated"))  # so that the children are ended

    print(f"{args.dir}: {shutil.disk_usage(args.dir).free / 1e9:.2f} GB free", flush=True)
    bench = Bench(args)
    turns = [c for c in chosen if c in ("plain", "raw")] * args.repeat
    for name in turns + [c for c in chosen if c not in ("plain", "raw")]:
        bench.scenario(name)
    print(f"{len(bench.failures)} failures")
    return 1 if bench.failures else 0


if __name__ == "__main__":
    sys.exit(main())
