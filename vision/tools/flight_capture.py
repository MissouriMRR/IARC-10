"""
Flight-day capture on the Raspberry Pi AI Camera (IMX500).

Saves, in one folder per run (~/flights/YYYY-MM-DD_HHMMSS[_name]/), which is also a
black-box session (format v1, FORMAT.md in the team's blackbox repo):
  YYYYMMDD_<n>_<idx>.jpg  high-resolution photos (every --interval s, plus on detections)
  frames.jsonl            black box: one line per frame, with or without detections, timing_ms, Pi temp/throttle
  detections.jsonl        one line per mine, same fields as mine_live.py --log (+ photo, altitude, attitude)
  photos.jsonl            one line per saved photo (time, exposure, telemetry), crash-safe
  camera.json, geo.txt    per-photo metadata in the team's format (only filled with telemetry)
  telemetry.jsonl         black box: t_unix, lat, lon, alt_m, roll, pitch, yaw (with --mavlink)
  mavlink.jsonl           raw MAVLink messages (with --mavlink)
  video.h264 + video_pts.txt  H.264 of every frame + timestamps (with --video 1280x960)
  session.json            settings of the run (black-box fields + extras)

center_px, box_px and image_size are always in full-sensor pixels (4056x3040),
whatever the photo size or ROI. Photos may be smaller (default 2028x1520 = half scale).

Two modes (--mode is required):
  dataset   training photos: 2028x1520 every 1 s (+1/s on detections), short exposure, no video
  blackbox  judge the model live: every frame + 1280x960 video, photos (2028x1520) only on detections
Any mode setting can still be changed on the command line (e.g. --photo-size 2028x1520, --video off).

Examples:
    python3 flight_capture.py --mode dataset --nominal-alt-ft 15
    python3 flight_capture.py --mode blackbox --grid 2 --name zone1
    python3 flight_capture.py --mode dataset --mavlink udpin:127.0.0.1:14552   # with drone telemetry
    python3 flight_capture.py --mode blackbox --simulate --out /tmp/flights    # laptop test, no camera

Stop with Ctrl-C or SIGTERM (kill <pid>); files are closed cleanly.
"""

import argparse
import datetime as dt
import json
import math
import os
import queue
import shutil
import signal
import sys
import threading
import time
import types

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


# --------------------------------------------------------------------------- helpers

def encode_jpeg(array, quality):
    """array is HxWx3 in picamera2 RGB888 memory order, which is B, G, R."""
    try:
        import simplejpeg
        return simplejpeg.encode_jpeg(np.ascontiguousarray(array), quality=quality, colorspace="BGR")
    except ImportError:
        import io
        from PIL import Image
        buf = io.BytesIO()
        Image.fromarray(np.ascontiguousarray(array[..., ::-1])).save(buf, "JPEG", quality=quality)
        return buf.getvalue()


def write_atomic(path, text):
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        f.write(text)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def free_mb(path):
    return shutil.disk_usage(path).free / 1e6


def rnd(v, n):
    return None if v is None else round(v, n)


# --------------------------------------------------------------------------- telemetry

class Telemetry(threading.Thread):
    """Reads MAVLink in the background, keeps the newest position/attitude and logs it raw."""

    TYPES = ["GLOBAL_POSITION_INT", "ATTITUDE", "GPS_RAW_INT", "SYSTEM_TIME", "DISTANCE_SENSOR", "HEARTBEAT"]

    def __init__(self, conn, baud, raw_path, tel_path, rangefinder_id):
        super().__init__(daemon=True)
        from pymavlink import mavutil
        self.mavutil = mavutil
        self.conn_str = conn
        self.master = mavutil.mavlink_connection(conn, baud=baud, source_system=254)
        self.log = open(raw_path, "a", buffering=1)          # every message, raw
        self.tel_log = open(tel_path, "a", buffering=1)      # black-box format, one line per ATTITUDE
        self.rangefinder_id = rangefinder_id
        self.lock = threading.Lock()
        self.state = {}
        self.times = {}
        self.stop_event = threading.Event()
        self.requested = False

    def run(self):
        while not self.stop_event.is_set():
            try:
                msg = self.master.recv_match(type=self.TYPES, blocking=True, timeout=0.5)
            except Exception as e:   # serial hiccup, bad packet: keep going
                print(f"[telemetry] {e}", flush=True)
                time.sleep(0.5)
                continue
            if msg is None:
                continue
            t = time.time()
            kind = msg.get_type()
            if kind == "HEARTBEAT":
                # Direct serial link (no MAVProxy): ask the FC to stream data once
                if not self.requested and msg.get_srcComponent() == 1:
                    self.master.mav.request_data_stream_send(
                        msg.get_srcSystem(), 1, self.mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
                    self.requested = True
                continue
            d = msg.to_dict()
            self.log.write(json.dumps({"time_unix": round(t, 6), **d}) + "\n")
            with self.lock:
                self.times[kind] = t
                if kind == "GLOBAL_POSITION_INT":
                    self.state.update(lat=d["lat"] / 1e7, lon=d["lon"] / 1e7,
                                      alt_rel=d["relative_alt"] / 1000, alt_msl=d["alt"] / 1000,
                                      heading=d["hdg"] / 100 if d["hdg"] != 65535 else None)
                elif kind == "ATTITUDE":
                    self.state.update(roll=math.degrees(d["roll"]), pitch=math.degrees(d["pitch"]),
                                      yaw=math.degrees(d["yaw"]))
                elif kind == "GPS_RAW_INT":
                    self.state.update(gps_fix=d["fix_type"], sats=d["satellites_visible"])
                elif kind == "SYSTEM_TIME" and d["time_unix_usec"] > 0:
                    self.state.update(clock_offset_s=d["time_unix_usec"] / 1e6 - t)
                elif kind == "DISTANCE_SENSOR":
                    rid = d["id"]
                    self.times[f"rangefinder{rid}"] = t
                    self.state[f"rangefinder{rid}_m"] = d["current_distance"] / 100
                    # outside [min, max] the sensor is reporting "no reading"
                    self.state[f"rangefinder{rid}_valid"] = d["min_distance"] <= d["current_distance"] <= d["max_distance"]
            if kind == "ATTITUDE":
                s = self.snapshot()
                alt, src = pick_altitude(s, self.rangefinder_id, None)
                self.tel_log.write(json.dumps({
                    "t_unix": round(t, 6), "lat": s.get("lat"), "lon": s.get("lon"),
                    "alt_m": rnd(alt, 3), "alt_source": src, "roll": rnd(s["roll"], 3),
                    "pitch": rnd(s["pitch"], 3), "yaw": rnd(s["yaw"], 3)}) + "\n")

    def snapshot(self):
        now = time.time()
        with self.lock:
            s = dict(self.state)
            times = dict(self.times)
        s["pos_age_s"] = rnd(now - times["GLOBAL_POSITION_INT"], 3) if "GLOBAL_POSITION_INT" in times else None
        s["att_age_s"] = rnd(now - times["ATTITUDE"], 3) if "ATTITUDE" in times else None
        for k, v in times.items():
            if k.startswith("rangefinder"):
                s[f"{k}_age_s"] = rnd(now - v, 3)
        return s

    def close(self):
        self.stop_event.set()
        self.join(timeout=2)
        self.log.close()
        self.tel_log.close()
        try:
            self.master.close()
        except Exception:
            pass


STALE_S = 2.0   # telemetry older than this is not trusted for the altitude


def pick_altitude(tel, rangefinder_id, nominal_m):
    """Best height above ground: lidar (rangefinder) > flight-controller relative altitude > fixed nominal."""
    rf = f"rangefinder{rangefinder_id}"
    if tel.get(f"{rf}_valid") and tel.get(f"{rf}_age_s", 1e9) < STALE_S:
        return tel[f"{rf}_m"], "lidar"
    if tel.get("alt_rel") is not None and tel.get("pos_age_s", 1e9) < STALE_S:
        return tel["alt_rel"], "baro"
    if nominal_m:
        return nominal_m, "nominal"
    return None, None


class PiStats:
    """CPU temperature, throttling, load and clock; read about once per second (cheap files + one vcgencmd)."""

    def __init__(self):
        self.last_cpu = self._cpu_times()
        self.has_vcgencmd = shutil.which("vcgencmd") is not None

    @staticmethod
    def _cpu_times():
        try:
            with open("/proc/stat") as f:
                v = [int(x) for x in f.readline().split()[1:]]
            return sum(v), v[3] + v[4]   # total, idle + iowait
        except (OSError, ValueError, IndexError):
            return None

    @staticmethod
    def _read_int(path):
        try:
            with open(path) as f:
                return int(f.read().strip())
        except (OSError, ValueError):
            return None

    def read(self):
        s = {}
        temp = self._read_int("/sys/class/thermal/thermal_zone0/temp")
        if temp is not None:
            s["cpu_temp_c"] = round(temp / 1000, 1)
        if self.has_vcgencmd:
            try:
                import subprocess
                out = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=1).stdout
                s["throttled"] = out.strip().split("=")[-1]   # "throttled=0x0" -> "0x0"
            except Exception:
                pass
        cpu = self._cpu_times()
        if cpu and self.last_cpu and cpu[0] > self.last_cpu[0]:
            total, idle = cpu[0] - self.last_cpu[0], cpu[1] - self.last_cpu[1]
            s["cpu_pct"] = round(100 * (1 - idle / total))
        self.last_cpu = cpu
        mhz = self._read_int("/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq")
        if mhz is not None:
            s["arm_mhz"] = mhz // 1000
        return s


class NoTelemetry:
    conn_str = None

    def snapshot(self):
        return {}

    def close(self):
        pass


# --------------------------------------------------------------------------- cameras

class PiCamera:
    def __init__(self, args, photo_size, tiles_fn, video=None):
        from picamera2 import Picamera2
        from picamera2.devices import IMX500
        self.imx500 = IMX500(args.model)
        self.picam2 = Picamera2(self.imx500.camera_num)
        controls = {"FrameRate": args.fps}
        if args.ae_short and not args.exposure_us:
            from libcamera import controls as lc
            controls["AeExposureMode"] = lc.AeExposureModeEnum.Short   # auto exposure, favouring short times
        if args.exposure_us:
            controls.update(ExposureTime=args.exposure_us, AeEnable=args.gain is None)
        if args.gain:
            controls.update(AnalogueGain=args.gain)
        buffers = 4 if photo_size[0] > 2028 else 6
        # video (optional): H.264 hardware encoder on a smaller second stream of the same frames
        lores = {"size": video["size"], "format": "YUV420"} if video else None
        config = self.picam2.create_video_configuration(
            main={"size": photo_size, "format": "RGB888"}, lores=lores, controls=controls, buffer_count=buffers)
        self.picam2.configure(config)
        self.video = video
        _, _, self.sensor_w, self.sensor_h = self.picam2.camera_properties["PixelArrayActiveAreas"][0]
        self.tiles = tiles_fn(self.sensor_w, self.sensor_h)
        print("Loading the model onto the camera (first time can take a minute)...", flush=True)
        self.imx500.show_network_fw_progress_bar()
        self.picam2.start()
        self.camera_info = {"sensor_mode": str(self.picam2.camera_configuration().get("sensor")),
                            "buffers": buffers}

    def start_video(self, session):
        """Records video.h264 + video_pts.txt (one timestamp per encoded frame, for the black box)."""
        if not self.video:
            return
        from picamera2.encoders import H264Encoder
        from picamera2.outputs import FileOutput
        self.encoder = H264Encoder(bitrate=self.video["bitrate"])
        self.picam2.start_encoder(self.encoder, FileOutput(os.path.join(session, "video.h264"),
                                                           pts=os.path.join(session, "video_pts.txt")),
                                  name="lores")

    def capture(self):
        request = self.picam2.capture_request()
        return request, request.get_metadata()

    def detections(self, metadata, roi, threshold):
        from mine_live import parse_detections
        return parse_detections(self.imx500, metadata, roi, threshold)

    def set_roi(self, roi):
        self.imx500.set_inference_roi_abs(roi)

    def stop(self):
        if self.video:
            try:
                self.picam2.stop_encoder()
            except Exception as e:
                print(f"[video] stop: {e}", flush=True)
        self.picam2.stop()


class FakeRequest:
    def __init__(self, array):
        self.array = array

    def make_array(self, name):
        return self.array.copy()

    def release(self):
        pass


class FakeCamera:
    """Laptop stand-in: random detections, one fixed noise image, real frame timing."""

    def __init__(self, args, photo_size, tiles_fn, video=None):
        self.sensor_w, self.sensor_h = 4056, 3040
        self.tiles = tiles_fn(self.sensor_w, self.sensor_h)
        self.fps = args.fps
        self.rng = np.random.default_rng(0)
        w, h = photo_size
        self.image = self.rng.integers(0, 255, (h, w, 3), dtype=np.uint8)
        self.next_t = time.time()
        self.camera_info = {"simulated": True}

    def capture(self):
        self.next_t += 1 / self.fps
        time.sleep(max(0.0, self.next_t - time.time()))
        return FakeRequest(self.image), {"SensorTimestamp": time.monotonic_ns(),
                                         "ExposureTime": 1000, "AnalogueGain": 1.0}

    def detections(self, metadata, roi, threshold):
        rx, ry, rw, rh = roi
        out = []
        if self.rng.random() < 0.1:
            x, y = rx + self.rng.random() * (rw - 40), ry + self.rng.random() * (rh - 40)
            for _ in range(self.rng.integers(1, 4)):   # int8-like duplicates for merge_duplicates
                out.append((0, float(self.rng.uniform(0.4, 0.9)), (x + self.rng.normal(0, 2), y, 30.0, 22.0)))
        return out

    def set_roi(self, roi):
        pass

    def start_video(self, session):
        pass

    def stop(self):
        pass


# --------------------------------------------------------------------------- photo writer

class PhotoWriter(threading.Thread):
    """Encodes and writes photos off the capture loop, then records their metadata."""

    def __init__(self, session, quality, camera_pitch):
        super().__init__(daemon=True)
        self.session = session
        self.quality = quality
        self.camera_pitch = camera_pitch
        self.queue = queue.Queue(maxsize=1)
        self.photos_log = open(os.path.join(session, "photos.jsonl"), "a", buffering=1)
        self.geo = open(os.path.join(session, "geo.txt"), "a", buffering=1)
        if self.geo.tell() == 0:
            self.geo.write("EPSG:4326\n")
        self.camera = {}
        self.camera_dirty = False
        self.lock = threading.Lock()
        self.saved = 0
        self.failed = 0
        self.bytes = 0

    def busy(self):
        return self.queue.full()

    def submit(self, array, record):
        self.queue.put_nowait((array, record))

    def run(self):
        while True:
            item = self.queue.get()
            if item is None:
                return
            array, record = item
            name = record["photo"]
            path = os.path.join(self.session, name)
            try:
                data = encode_jpeg(array, self.quality)
                with open(path + ".part", "wb") as f:
                    f.write(data)
                os.replace(path + ".part", path)
            except Exception as e:
                self.failed += 1
                print(f"[photo] {name} failed: {e}", flush=True)
                continue
            self.saved += 1
            self.bytes += len(data)
            record["jpeg_bytes"] = len(data)
            self.photos_log.write(json.dumps(record) + "\n")
            tel = record["telemetry"]
            alt = record["altitude_m"]
            have_pos = tel.get("lat") is not None
            have_att = tel.get("roll") is not None
            rot = ([rnd(tel["roll"], 4), rnd(tel["pitch"] + self.camera_pitch, 4), rnd(tel["yaw"], 4)]
                   if have_att else [None, None, None])
            with self.lock:
                self.camera[name] = {
                    "rotation_deg": rot,
                    "drone_coordinates": [tel["lat"], tel["lon"]] if have_pos else [None, None],
                    "altitude": rnd(alt, 3),
                }
                self.camera_dirty = True
            if have_pos and have_att and alt is not None:
                self.geo.write(f"{name} {tel['lon']:.7f} {tel['lat']:.7f} {alt:.3f} "
                               f"{rot[0]} {rot[1]} {rot[2]}\n")

    def flush_camera_json(self, force=False):
        with self.lock:
            if not (self.camera_dirty or force):
                return
            text = json.dumps(self.camera)
            self.camera_dirty = False
        write_atomic(os.path.join(self.session, "camera.json"), text)

    def close(self):
        self.queue.put(None)
        self.join()
        self.flush_camera_json(force=True)
        self.photos_log.close()
        self.geo.close()


# --------------------------------------------------------------------------- main

# Two ways to fly. Any of these can still be changed on the command line.
MODES = {
    # training photos: timed, short exposure, no video competing for the Pi. 2028x1520 from the running stream:
    # measured on the Pi 2026-12-03 (vision/training/pi_tests): ~0.2 s per photo and the model keeps 14.4 analyses/s;
    # 4056x3040 (sensor full mode) drops the model to 2.7/s.
    "dataset": {"photo_size": "2028x1520", "interval": 1.0, "det_photo_rate": 1.0, "video": "off", "ae_short": 1},
    # judge the model live: every frame logged + video for the replay, photos only on detections
    "blackbox": {"photo_size": "2028x1520", "interval": 0.0, "det_photo_rate": 1.0, "video": "1280x960", "ae_short": 0},
}


def new_session(root, name=None):
    os.makedirs(root, exist_ok=True)
    now = dt.datetime.now()
    day_index = sum(1 for d in os.listdir(root) if d.startswith(now.strftime("%Y-%m-%d_")))
    path = os.path.join(root, now.strftime("%Y-%m-%d_%H%M%S") + (f"_{name}" if name else ""))
    os.makedirs(path)
    return path, f"{now:%Y%m%d}_{day_index}"


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--model", default="network.rpk")
    p.add_argument("--labels", default="labels.txt")
    p.add_argument("--model-name", default="robust2", help="model name written to session.json")
    p.add_argument("--name", help="short run name added to the folder, e.g. zone1_15ft")
    p.add_argument("--notes", default="", help="free text for session.json")
    p.add_argument("--out", default=os.path.expanduser("~/flights"), help="folder for the session folders")
    p.add_argument("--mode", choices=sorted(MODES), required=True,
                   help="dataset = many sharp high-res photos for training; "
                        "blackbox = every frame + video + timing to judge the model live")
    p.add_argument("--video", help="H.264 video of every frame at this size, e.g. 1280x960, or 'off' "
                                   "(mode default: dataset off, blackbox 1280x960)")
    p.add_argument("--video-bitrate", type=int, default=4_000_000)
    p.add_argument("--threshold", type=float, default=0.4)
    p.add_argument("--fps", type=int, default=15, help="camera frames per second (15 measured OK on the Pi)")
    p.add_argument("--photo-size", help="2028x1520 (full view, half scale; default in both modes). 4056x3040 is "
                                        "possible but drops the model to ~2.7 analyses/s on the Pi Zero 2 W")
    p.add_argument("--quality", type=int, default=92, help="JPEG quality")
    p.add_argument("--interval", type=float,
                   help="seconds between timed photos, 0 = off (mode default: dataset 1, blackbox 0)")
    p.add_argument("--det-photo-rate", type=float,
                   help="max extra photos per second when there are detections, 0 = off (mode default: 1)")
    p.add_argument("--ae-short", type=int, choices=[0, 1],
                   help="1 = auto exposure prefers short times (less motion blur) (mode default: dataset 1, blackbox 0)")
    p.add_argument("--min-free-mb", type=float, default=500, help="stop saving photos below this free space")
    p.add_argument("--grid", type=int, default=1, help="ROI scan: 1 = whole sensor, 2 = 2x2 tiles ...")
    p.add_argument("--overlap", type=float, default=0.1)
    p.add_argument("--settle", type=int, default=1, help="frames to skip after changing the ROI")
    p.add_argument("--merge", type=float, default=1.0, help="duplicate-box merge radius (0 = off)")
    p.add_argument("--exposure-us", type=int, help="fixed exposure time in us (short = less motion blur)")
    p.add_argument("--gain", type=float, help="fixed analogue gain (with --exposure-us)")
    p.add_argument("--mavlink", help="MAVLink connection, e.g. udpin:127.0.0.1:14552 or /dev/serial0 (off by default)")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--nominal-alt-ft", type=float,
                   help="planned flight height (e.g. 15 or 20); used only when telemetry gives no altitude")
    p.add_argument("--rangefinder-id", type=int, default=2,
                   help="MAVLink DISTANCE_SENSOR id of the downward lidar (team's rangefinder3 = 2)")
    p.add_argument("--camera-pitch", type=float, default=-90.0,
                   help="added to the drone pitch in camera.json/geo.txt (-90 = camera looking down, as in team files)")
    p.add_argument("--simulate", action="store_true", help="no camera: fake frames and detections (laptop test)")
    p.add_argument("--duration", type=float, default=0, help="stop after this many seconds (0 = run until stopped)")
    args = p.parse_args()
    for k, v in MODES[args.mode].items():   # mode defaults, unless given on the command line
        if getattr(args, k) is None:
            setattr(args, k, v)
    photo_size = tuple(int(v) for v in args.photo_size.lower().split("x"))
    nominal_m = args.nominal_alt_ft * 0.3048 if args.nominal_alt_ft else None
    video = None
    if args.video and args.video.lower() != "off":
        video = {"size": tuple(int(v) for v in args.video.lower().split("x")), "bitrate": args.video_bitrate}

    if args.simulate and "picamera2" not in sys.modules:
        # mine_live imports picamera2 at the top; give it empty stand-ins on the laptop
        fake = types.ModuleType("picamera2")
        fake.MappedArray = fake.Picamera2 = None
        devices = types.ModuleType("picamera2.devices")
        devices.IMX500 = None
        sys.modules.update({"picamera2": fake, "picamera2.devices": devices})
    from mine_live import make_tiles, merge_duplicates

    if args.simulate:
        labels = ["mine"]
    else:
        with open(args.labels) as f:
            labels = [line.strip() for line in f if line.strip()]

    # SIGTERM (systemd stop, kill) takes the same clean path as Ctrl-C
    def on_term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)

    tiles_fn = lambda w, h: make_tiles(w, h, args.grid, args.overlap)
    camera = (FakeCamera if args.simulate else PiCamera)(args, photo_size, tiles_fn, video)
    session, prefix = new_session(args.out, args.mode + (f"_{args.name}" if args.name else ""))
    tel = NoTelemetry()
    if args.mavlink:
        # a telemetry problem must never cost the photos: warn and go on without it
        try:
            tel = Telemetry(args.mavlink, args.baud, os.path.join(session, "mavlink.jsonl"),
                            os.path.join(session, "telemetry.jsonl"), args.rangefinder_id)
            tel.start()
        except Exception as e:
            print(f"!! telemetry OFF ({type(e).__name__}: {e}); photos and detections continue", flush=True)
            args.mavlink = None
    writer = PhotoWriter(session, args.quality, args.camera_pitch)
    writer.start()
    detlog = open(os.path.join(session, "detections.jsonl"), "a", buffering=1)
    framelog = open(os.path.join(session, "frames.jsonl"), "a", buffering=1)
    pistats = PiStats()
    # SensorTimestamp is CLOCK_MONOTONIC (time since boot): wall clock = sensor + this offset.
    # The Pi's wall clock comes from NTP and can be wrong in the field: with telemetry, the GPS time
    # (MAVLink SYSTEM_TIME) is in telemetry clock_offset_s / mavlink.jsonl to correct it afterwards.
    mono_to_unix_ns = time.time_ns() - time.clock_gettime_ns(time.CLOCK_MONOTONIC)

    write_atomic(os.path.join(session, "session.json"), json.dumps({
        # black-box format v1 (FORMAT.md in the team's blackbox repo)
        "version": 1, "source": "laptop" if args.simulate else "pi",
        "name": args.name or os.path.basename(session),
        "date": dt.datetime.now().astimezone().isoformat(timespec="seconds"),
        "model": {"name": args.model_name, "file": args.model},
        "threshold": args.threshold, "merge": args.merge, "grid": args.grid,
        "image_size": [camera.sensor_w, camera.sensor_h],
        "video_size": list(video["size"]) if video else list(photo_size),
        "fps_nominal": args.fps,
        "altitude_ft": args.nominal_alt_ft,
        "notes": args.notes,
        # flight-capture extras
        "mode": args.mode,
        "start_time_unix": time.time(),
        "clock": {"mono_to_unix_ns": mono_to_unix_ns,
                  "note": "t_unix/time_unix = (sensor_timestamp_ns + mono_to_unix_ns) / 1e9 = frame exposure "
                          "time on the Pi wall clock (NTP; may be off in the field, see telemetry clock_offset_s)"},
        "args": vars(args), "photo_size": photo_size,
        "tiles": camera.tiles, "labels": labels, "photo_prefix": prefix, "camera": camera.camera_info,
        "nominal_alt_m": nominal_m,
        "altitude_priority": "lidar (DISTANCE_SENSOR id rangefinder_id) > baro (relative_alt) > nominal",
        "note": "center_px/box_px/image_size/roi in full-sensor pixels; photos are photo_size "
                "(scale photo_size/image_size), same full field of view",
    }, indent=1))

    tiles = camera.tiles
    print(f"MODE {args.mode.upper()}  photos {photo_size[0]}x{photo_size[1]} every "
          f"{args.interval or '-'} s + {args.det_photo_rate}/s on detections  "
          f"video {args.video if video else 'off'}  short exposure {'on' if args.ae_short else 'off'}", flush=True)
    print(f"Session {session}  photos {photo_size[0]}x{photo_size[1]}  "
          f"{'ROI scan %d tiles' % len(tiles) if len(tiles) > 1 else 'whole sensor'}  "
          f"telemetry {args.mavlink or 'off'}", flush=True)
    print("Running, Ctrl-C to stop", flush=True)

    tile, wait = 0, args.settle + 1
    camera.set_roi(tiles[tile])
    try:
        camera.start_video(session)
    except Exception as e:   # video is optional: never lose the photos over it
        print(f"!! video OFF ({type(e).__name__}: {e}); photos and detections continue", flush=True)
        camera.video = None
    frame_idx, photo_idx = 0, 0
    pi_now = pistats.read()
    last_timed, last_det_photo = 0.0, 0.0
    counts = {"timed": 0, "det": 0, "busy": 0, "dets": 0, "analyses": 0}
    free = free_mb(session)
    disk_ok = free >= args.min_free_mb
    if not disk_ok:
        print(f"!! free space {free:.0f} MB < {args.min_free_mb:.0f} MB: no photos, detections only", flush=True)
    start = last_status = last_camjson = time.time()
    try:
        while True:
            t0 = time.perf_counter()
            request, metadata = camera.capture()
            timing = {"wait_metadata": round((time.perf_counter() - t0) * 1000, 2)}
            analysed = False
            try:
                now = time.time()
                # exposure time of this frame on the wall clock (SensorTimestamp is CLOCK_MONOTONIC);
                # the frame reaches us ~45 ms later, kept as timing_ms["sensor_to_script"]
                sensor_ts = metadata.get("SensorTimestamp")
                frame_t = (sensor_ts + mono_to_unix_ns) / 1e9 if sensor_ts else now
                timing["sensor_to_script"] = round((now - frame_t) * 1000, 1)
                detections = []
                roi = tiles[tile]
                if wait > 0:   # the ROI just changed; this frame may still use the previous one
                    wait -= 1
                else:
                    t0 = time.perf_counter()
                    detections = camera.detections(metadata, roi, args.threshold)
                    t1 = time.perf_counter()
                    timing["parse"] = round((t1 - t0) * 1000, 2)
                    if detections is not None:
                        detections = merge_duplicates(detections, args.merge)
                        timing["merge"] = round((time.perf_counter() - t1) * 1000, 2)
                        counts["analyses"] += 1
                        analysed = True
                    else:
                        detections = []
                    if len(tiles) > 1:
                        tile = (tile + 1) % len(tiles)
                        camera.set_roi(tiles[tile])
                        wait = args.settle

                # decide on a photo of this exact frame
                reason = None
                if disk_ok:
                    if detections and args.det_photo_rate > 0 and now - last_det_photo >= 1 / args.det_photo_rate:
                        reason = "detection"
                    elif args.interval > 0 and now - last_timed >= args.interval:
                        reason = "timed"
                photo = None
                if reason or detections:
                    tel_now = tel.snapshot()
                    alt_m, alt_src = pick_altitude(tel_now, args.rangefinder_id, nominal_m)
                if reason and writer.busy():
                    counts["busy"] += 1
                elif reason:
                    photo = f"{prefix}_{photo_idx:04d}.jpg"
                    photo_idx += 1
                    if reason == "detection":
                        last_det_photo = now
                        counts["det"] += 1
                    else:
                        last_timed = now
                        counts["timed"] += 1
                    t0 = time.perf_counter()
                    array = request.make_array("main")
                    timing["photo_copy"] = round((time.perf_counter() - t0) * 1000, 2)
                    writer.submit(array, {
                        "photo": photo, "reason": reason, "time_unix": round(frame_t, 6),
                        "sensor_timestamp_ns": metadata.get("SensorTimestamp"),
                        "exposure_us": metadata.get("ExposureTime"), "analogue_gain": metadata.get("AnalogueGain"),
                        "lux": metadata.get("Lux"), "photo_size": list(photo_size),
                        "image_size": [camera.sensor_w, camera.sensor_h], "roi": list(roi),
                        "n_detections": len(detections),
                        "altitude_m": rnd(alt_m, 3), "altitude_source": alt_src, "telemetry": tel_now,
                    })
            finally:
                request.release()

            t0 = time.perf_counter()
            frame_dets = []
            for cls, score, (x, y, w, h) in detections:
                frame_dets.append({
                    "label": labels[cls] if cls < len(labels) else str(cls),
                    "conf": round(score, 3),
                    "center_px": [round(x + w / 2, 1), round(y + h / 2, 1)],
                    "box_px": [round(x, 1), round(y, 1), round(w, 1), round(h, 1)],
                })
            for cls, score, (x, y, w, h) in detections:
                detlog.write(json.dumps({
                    "time_unix": round(frame_t, 6),
                    "sensor_timestamp_ns": metadata.get("SensorTimestamp"),
                    "label": labels[cls] if cls < len(labels) else str(cls),
                    "conf": round(score, 3),
                    "center_px": [round(x + w / 2, 1), round(y + h / 2, 1)],
                    "box_px": [round(x, 1), round(y, 1), round(w, 1), round(h, 1)],
                    "image_size": [camera.sensor_w, camera.sensor_h],
                    "roi": list(roi),
                    "photo": photo,
                    "altitude_m": rnd(alt_m, 3),
                    "altitude_source": alt_src,
                    "lat": tel_now.get("lat"),
                    "lon": tel_now.get("lon"),
                    "roll": rnd(tel_now.get("roll"), 3),
                    "pitch": rnd(tel_now.get("pitch"), 3),
                    "yaw": rnd(tel_now.get("yaw"), 3),
                }) + "\n")
            counts["dets"] += len(detections)
            # black-box line: every frame, with or without detections
            timing["write"] = round((time.perf_counter() - t0) * 1000, 2)
            line = {"frame": frame_idx, "t_unix": round(frame_t, 6),
                    "sensor_timestamp_ns": metadata.get("SensorTimestamp"),
                    "roi": list(roi), "detections": frame_dets, "timing_ms": timing, "pi": pi_now}
            if not analysed:
                line["analysed"] = False   # ROI settle frame (or no inference output): not a real "nothing found"
            if photo:
                line["photo"] = photo
            framelog.write(json.dumps(line) + "\n")
            frame_idx += 1

            if now - last_status >= 1.0:
                free = free_mb(session)
                if disk_ok and free < args.min_free_mb:
                    disk_ok = False
                    print(f"!! free space {free:.0f} MB < {args.min_free_mb:.0f} MB: photos stopped, "
                          "detections still logged", flush=True)
                elif not disk_ok and free > args.min_free_mb + 100:
                    disk_ok = True
                    print("free space back, photos resumed", flush=True)
                t = tel.snapshot()
                if args.mavlink:
                    if t.get("lat") is None:
                        ts = "tel: waiting"
                    else:
                        ts = f"tel: fix {t.get('gps_fix')} sats {t.get('sats')} age {t['pos_age_s']:.1f}s"
                else:
                    ts = "tel: off"
                a, src = pick_altitude(t, args.rangefinder_id, nominal_m)
                ts += f" | alt {a:.2f} m ({src})" if a is not None else " | alt ?"
                pi_now = pistats.read()
                if "cpu_temp_c" in pi_now:
                    ts += f" | {pi_now['cpu_temp_c']:.0f}C"
                if pi_now.get("throttled", "0x0") != "0x0":
                    ts += f" THROTTLED {pi_now['throttled']}"
                rate = counts["analyses"] / (now - last_status)
                print(f"[{now - start:6.0f}s] {rate:4.1f} an/s | photos {writer.saved} "
                      f"(timed {counts['timed']}, det {counts['det']}, busy-skip {counts['busy']}, "
                      f"fail {writer.failed}) {writer.bytes / 1e6:.0f} MB | dets {counts['dets']} | "
                      f"free {free:.0f} MB{'' if disk_ok else ' PHOTOS OFF'} | {ts}", flush=True)
                counts["analyses"] = 0
                last_status = now
            if now - last_camjson >= 5.0:
                writer.flush_camera_json()
                last_camjson = now
            if args.duration and now - start >= args.duration:
                break
    except KeyboardInterrupt:
        print("\nStopping...", flush=True)
    finally:
        signal.signal(signal.SIGTERM, signal.SIG_IGN)   # don't interrupt the cleanup
        camera.stop()
        writer.close()
        detlog.close()
        framelog.close()
        tel.close()
        print(f"Saved {writer.saved} photos, {counts['dets']} detections in {session}", flush=True)


if __name__ == "__main__":
    main()
