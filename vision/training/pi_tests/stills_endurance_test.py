"""Pi test: model inference rate while taking JPEG stills, then an endurance run.

Phases (one process, the network firmware is loaded once):
  base   60 s  2028x1520 stream, no stills            -> inference rate baseline
  half  120 s  2028x1520, one JPEG every 2 s           -> still time, inference rate
  full  120 s  4056x3040 (10 fps), one JPEG every 2 s  -> same at full resolution
  endure 720 s 2028x1520, one JPEG every 2 s           -> temperature / throttling / memory
Run on the Pi with the camera free (stop mine_live first):
    python3 stills_endurance_test.py network.rpk
Every 10 s: temp, throttled, MemAvailable, load, inference/s, still times. Prints a summary per phase.
"""

import json
import os
import subprocess
import sys
import threading
import time

from picamera2 import Picamera2
from picamera2.devices import IMX500

OUT = "/tmp/hires_test"
os.makedirs(OUT, exist_ok=True)
PHASES = [
    ("base", (2028, 1520), 15, 60, 0),
    ("half", (2028, 1520), 15, 120, 2),
    ("full", (4056, 3040), 10, 120, 2),
    ("endure", (2028, 1520), 15, 720, 2),
]


def sh(cmd):
    return subprocess.run(cmd, shell=True, capture_output=True, text=True).stdout.strip()  # noqa: PLW1510


def mem_avail_mb():
    for line in open("/proc/meminfo"):  # noqa: SIM115
        if line.startswith("MemAvailable"):
            return int(line.split()[1]) // 1024


imx = IMX500(sys.argv[1] if len(sys.argv) > 1 else "network.rpk")
cam = Picamera2(imx.camera_num)
imx.show_network_fw_progress_bar()
summary = {}
for name, size, fps, dur, every in PHASES:
    try:
        cam.configure(
            cam.create_video_configuration(
                main={"size": size, "format": "RGB888"},
                controls={"FrameRate": fps},
                buffer_count=4 if size[0] < 3000 else 2,
            )
        )
        cam.start()
    except Exception as e:
        print(f"[{name}] could not start: {e!r}", flush=True)
        summary[name] = {"error": repr(e)}
        try:
            cam.stop()
        except Exception:  # noqa: S110
            pass
        continue
    for _ in range(100):  # wait for the network to answer
        if imx.get_outputs(cam.capture_metadata()) is not None:
            break
    stop = threading.Event()
    stills, still_err = [], []

    def shooter():
        k = 0
        while not stop.wait(every):  # noqa: B023
            t = time.time()
            try:
                p = f"{OUT}/{name}_{k % 5}.jpg"  # noqa: B023
                cam.capture_file(p)
                stills.append((time.time() - t, os.path.getsize(p)))  # noqa: B023
            except Exception as e:
                still_err.append(repr(e))  # noqa: B023
            k += 1

    th = threading.Thread(target=shooter, daemon=True)
    if every:
        th.start()
    t0 = last = time.time()
    n_out = n_frames = 0
    gaps, prev_out = [], time.time()
    rows = []
    win_out = 0
    while time.time() - t0 < dur:
        md = cam.capture_metadata()
        n_frames += 1
        if imx.get_outputs(md) is not None:
            now = time.time()
            gaps.append(now - prev_out)
            prev_out = now
            n_out += 1
            win_out += 1
        if time.time() - last >= 10:
            now = time.time()
            r = {
                "t": round(now - t0),
                "inf_per_s": round(win_out / (now - last), 1),
                "temp": sh("vcgencmd measure_temp").split("=")[-1],
                "throttled": sh("vcgencmd get_throttled").split("=")[-1],
                "mem_avail_mb": mem_avail_mb(),
                "load": os.getloadavg()[0],
                "stills": len(stills),
            }
            rows.append(r)
            print(f"[{name}] {json.dumps(r)}", flush=True)
            last, win_out = now, 0
    stop.set()
    if every:
        th.join(timeout=10)
    cam.stop()
    el = time.time() - t0
    st = sorted(s[0] for s in stills)
    summary[name] = {
        "size": size,
        "seconds": round(el),
        "frames_per_s": round(n_frames / el, 1),
        "inferences_per_s": round(n_out / el, 1),
        "max_gap_s": round(max(gaps), 2) if gaps else None,
        "stills": len(stills),
        "still_errors": still_err[:3],
        "still_s_median": round(st[len(st) // 2], 2) if st else None,
        "still_s_max": round(st[-1], 2) if st else None,
        "still_kb_median": sorted(s[1] for s in stills)[len(stills) // 2] // 1024
        if stills
        else None,
        "min_mem_avail_mb": min((r["mem_avail_mb"] for r in rows), default=None),
        "max_temp": max((r["temp"] for r in rows), default=None),
        "throttled_seen": sorted({r["throttled"] for r in rows}),
    }
    print(f"SUMMARY {name} {json.dumps(summary[name])}", flush=True)
print("ALL " + json.dumps(summary), flush=True)
print("HIRES-TEST-DONE", flush=True)
