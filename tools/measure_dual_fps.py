"""Measure NT533 UVC deliveries and DSI submissions on Windows, without saving images.

Close other camera/COM clients and finish transfers/calibrations before starting.
The normal HELLO handshake starts a new CDC session. No SET or EXEC is issued.
Only a downstream receiver can confirm actual MIPI reception.

    python tools/measure_dual_fps.py --seconds 300
    python tools/measure_dual_fps.py --poll 0   # status only at start and end
    python tools/measure_dual_fps.py --replay path/to/dual_rx.csv
"""
import argparse
from bisect import bisect_left
from concurrent.futures import ThreadPoolExecutor
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import sys
import threading
import time


COUNTERS = ("dsi_submitted", "dsi_dropped", "dsi_overruns", "dsi_restarts")
MODE = {"fps": 60, "output_route_active": 2, "mipi_source_active": 0}


def summarize(rx_file):
    """Read either a new measurement or a previous pair of *_rx/status.csv logs."""
    if not rx_file.name.endswith("_rx.csv"):
        raise ValueError("Expected a file ending in _rx.csv")
    with rx_file.open(encoding="utf-8-sig", newline="") as f:
        times = [float(row["time_s"]) for row in csv.DictReader(f)]
    status_file = rx_file.with_name(rx_file.name[:-len("_rx.csv")] + "_status.csv")
    with status_file.open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    stamps = [float(row["time_s"]) for row in rows]
    for samples in (times, stamps):
        if len(samples) < 2 or any(b <= a for a, b in zip(samples, samples[1:])):
            raise ValueError("Need at least two increasing timestamps in each log")
    if any(int(row[key]) != val for row in rows for key, val in MODE.items()):
        raise ValueError("Expected dual Normal Video at 60 FPS throughout the run")
    for a, b in zip(rows, rows[1:]):
        if any(int(b[k]) < int(a[k]) for k in COUNTERS):
            raise ValueError("DSI counters reset during measurement")

    # Only label a pause as FFC when board status actually overlaps it.
    calibrating = [r["shutter_calibrating"].lower() in ("true", "1") for r in rows]
    calibrated = [t for t, active in zip(stamps, calibrating) if active]
    gaps, ffc, intervals = [], [], []
    for a, b in zip(times, times[1:]):
        if b - a >= 0.180:
            confirmed = any(a <= t <= b for t in calibrated)
            gaps.append(dict(start_s=a, gap_ms=round((b - a) * 1000, 2), ffc_confirmed=confirmed))
            if confirmed:
                ffc.append((a, b))
                continue
        intervals.append(b - a)
    if not intervals:
        raise ValueError("No frames outside calibration")
    # Fixed non-overlapping two-second windows. Unknown stalls still count.
    rates = [(bisect_left(times, s + 2) - bisect_left(times, s)) / 2
             for s in range(0, int(times[-1]) - 1, 2)
             if not any(a < s + 2 and b > s for a, b in ffc)]
    delta = {k: int(rows[-1][k]) - int(rows[0][k]) for k in COUNTERS}
    elapsed = stamps[-1] - stamps[0]
    # Use actual counter deltas. Never treat queue rejects as submitted frames.
    normal_time = normal_submits = 0
    for i in range(1, len(stamps)):
        if calibrating[i - 1] or calibrating[i]:
            continue
        normal_time += stamps[i] - stamps[i - 1]
        normal_submits += int(rows[i]["dsi_submitted"]) - int(rows[i - 1]["dsi_submitted"])
    return dict(
        uvc_frames=len(times), uvc_fps=round((len(times) - 1) / (times[-1] - times[0]), 3),
        uvc_fps_excluding_confirmed_ffc=round(len(intervals) / sum(intervals), 3),
        max_gap_ms_excluding_confirmed_ffc=round(max(intervals) * 1000, 2),
        windows_2s_excluding_confirmed_ffc=len(rates),
        min_2s_fps=min(rates, default=None), windows_below_60_fps=sum(x < 60 for x in rates),
        windows_below_55_fps=sum(x < 55 for x in rates),
        long_gaps=gaps, status_samples=len(rows), status_seconds=round(elapsed, 3),
        dsi_submitted_per_s=round(delta["dsi_submitted"] / elapsed, 3),
        dsi_submitted_per_s_excluding_observed_ffc=(
            round(normal_submits / normal_time, 3) if normal_time else None),
        dsi_normal_observed_s=round(normal_time, 3),
        **delta,
    )


def request_reader(port):
    from thermal_toolkit.features.serial_terminal.protocol import Frame, FrameParser, RESPONSE
    parser = FrameParser()
    request_id = 0

    def request(command):
        nonlocal request_id
        request_id += 1
        port.write(f"@{request_id} {command}\r\n".encode("ascii"))
        end = time.perf_counter() + 2
        while time.perf_counter() < end:
            for item in parser.feed(port.read(port.in_waiting or 1)):
                if isinstance(item, Frame) and item.kind == RESPONSE and item.request_id == request_id:
                    reply = item.json()
                    if not reply.get("ok"):
                        raise RuntimeError(f"{command} failed: {reply}")
                    return reply
        raise TimeoutError(command)

    return request


def capture(cap, request, folder, seconds, poll):
    stop = threading.Event()
    start = time.perf_counter()

    def monitor():
        with (folder / "dual_status.csv").open("x", newline="") as f:
            writer = None
            deadline = start
            while True:
                final = stop.is_set()
                before = time.perf_counter()
                status = request("GET system status")
                after = time.perf_counter()
                if writer is None:
                    writer = csv.DictWriter(f, ["time_s", "rtt_ms", *status])
                    writer.writeheader()
                writer.writerow(dict(time_s=round((before + after) / 2 - start, 6),
                                     rtt_ms=round((after - before) * 1000, 3), **status))
                f.flush()
                check_mode(status)
                if final:
                    return
                deadline = max(after, deadline + poll)
                stop.wait(max(0, deadline - after) if poll else None)

    with (folder / "dual_rx.csv").open("x", newline="") as f, ThreadPoolExecutor(1) as pool:
        writer = csv.writer(f)
        writer.writerow(["n", "time_s", "gap_ms", "read_ms"])
        monitoring = pool.submit(monitor)
        n, previous, report = 0, None, 10
        try:
            while time.perf_counter() - start < seconds:
                if monitoring.done():
                    monitoring.result()
                before = time.perf_counter()
                ok, frame = cap.read()
                now = time.perf_counter()
                if not ok or frame is None or frame.shape[:2] != (480, 640):
                    raise RuntimeError("UVC stream lost or wrong resolution")
                n += 1
                gap = (now - previous) * 1000 if previous is not None else 0
                writer.writerow([n, round(now - start, 6), round(gap, 3), round((now - before) * 1000, 3)])
                previous = now
                if now - start >= report:
                    f.flush()
                    print(f"{now - start:.1f}s: {n} frames", flush=True)
                    report += 10
        finally:
            stop.set()
        monitoring.result()


def check_mode(status):
    expected = dict(MODE, liveview=True, test_pattern=0, recording=False, capture_busy=False)
    if any(status.get(k) != v for k, v in expected.items()):
        raise RuntimeError("Expected idle NT533 liveview, dual Normal Video, 60 FPS: " + str(status))


def measure(args):
    if sys.platform != "win32":
        raise RuntimeError("Live measurement requires Windows DirectShow")
    toolkit = args.toolkit
    if not toolkit:
        toolkit = next((p / "08_Tool" / "Thermal_Image_Toolkit" for p in Path(__file__).resolve().parents
                        if (p / "08_Tool" / "Thermal_Image_Toolkit" / "thermal_toolkit").is_dir()), None)
    if not toolkit or not (toolkit / "thermal_toolkit").is_dir():
        raise ValueError("Specify --toolkit with the Thermal_Image_Toolkit directory")
    sys.path.insert(0, str(toolkit))
    from PyQt5.QtCore import QCoreApplication
    import serial
    from serial.tools.list_ports import comports
    from thermal_toolkit.uvc.capture import UvcCaptureThread, cv2
    from thermal_toolkit.uvc.devices import enumerate_camera_devices

    # Keep a strong reference for Qt multimedia enumeration.
    _app = QCoreApplication.instance() or QCoreApplication([])
    cameras = [c for c in enumerate_camera_devices()
               if "vid_0603&pid_8612&mi_02" in c["device_id"].lower()]
    ports = [p.device for p in comports() if (p.vid, p.pid) == (0x0603, 0x8612)]
    if len(cameras) != 1 or len(ports) != 1:
        raise RuntimeError("Connect exactly one NT533 camera with Virtual COM")
    camera = cameras[0]
    folder = args.out or (toolkit / "Thermal_RAW_Results" / "uvc_fps_diagnostics"
                          / datetime.now().strftime("%Y%m%d_%H%M%S"))
    with serial.Serial(ports[0], 115200, timeout=0.2, write_timeout=1) as port:
        request = request_reader(port)
        hello = request("HELLO")
        if hello.get("device") != "NT533":
            raise RuntimeError("Unexpected Virtual COM device")
        check_mode(request("GET system status"))
        if camera not in enumerate_camera_devices():
            raise RuntimeError("UVC enumeration changed during handshake")
        folder.mkdir(parents=True, exist_ok=False)
        print(f"{folder}  {hello.get('firmware')}  {camera['name']}  {ports[0]}", flush=True)
        worker = UvcCaptureThread(camera["index"], 640, 480, 60, 1, capture_mode="novatek_mjpg",
                                  camera_device_id=camera["device_id"], camera_name=camera["name"])
        cap = worker._open_capture()
        try:
            if not cap.isOpened() or int(cap.get(cv2.CAP_PROP_FOURCC)) != cv2.VideoWriter_fourcc(*"MJPG"):
                raise RuntimeError("Cannot open NT533 MJPG stream")
            capture(cap, request, folder, args.seconds, args.poll)
        finally:
            cap.release()
    return folder / "dual_rx.csv"


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--toolkit", type=Path, help="Thermal_Image_Toolkit root")
    parser.add_argument("--out", type=Path, help="new directory for logs")
    parser.add_argument("--seconds", type=int, default=300)
    parser.add_argument("--poll", type=float, default=.25, help="seconds between status reads, 0 for endpoints")
    parser.add_argument("--replay", type=Path, help="analyze existing *_rx.csv and *_status.csv without hardware")
    args = parser.parse_args()
    if args.seconds < 3 or not math.isfinite(args.poll) or (args.poll and args.poll < .1):
        parser.error("Use at least 3 seconds and poll 0 or >= 0.1")
    rx = args.replay or measure(args)
    result = json.dumps(summarize(rx), indent=2)
    if not args.replay:
        (rx.parent / "summary.json").write_text(result + "\n", encoding="utf-8")
    print(result)


if __name__ == "__main__":
    main()
