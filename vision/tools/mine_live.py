"""
Live mine detection on the Raspberry Pi AI Camera (IMX500).

Runs an Ultralytics YOLO model exported with format="imx" and packaged into a
network.rpk with imx500-package. Detections run on the camera chip; the Pi only
reads the results.

Text only (prints detections in the terminal):
    python3 mine_live.py --model network.rpk --labels labels.txt

Text + live video with boxes, open http://<pi-ip>:8000 in a browser:
    python3 mine_live.py --model network.rpk --labels labels.txt --stream

Also save every detection as JSON lines for the coordinates team; center_px,
box_px and image_size always refer to the full sensor image (4056x3040),
whatever the video size or ROI:
    python3 mine_live.py --model network.rpk --labels labels.txt --log detections.jsonl

ROI scan: the chip looks at one tile of the sensor per frame, cycling through a
2x2 grid of half-size tiles, so mines arrive ~2x bigger at the cost of each tile
being analysed less often:
    python3 mine_live.py --model network.rpk --labels labels.txt --grid 2 --stream
Printed positions are in full-sensor pixels.
"""

import argparse
import io
import json
import socketserver
import time
from http import server
from threading import Condition, Lock

import numpy as np
from picamera2 import MappedArray, Picamera2
from picamera2.devices import IMX500

PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><title>Mine detection live</title>
<style>body{margin:0;background:#111;color:#eee;font-family:sans-serif;text-align:center}
img{max-width:100%;height:auto}</style></head>
<body><h3>Mine detection live</h3><img src="stream.mjpg"></body></html>
"""


class StreamingOutput(io.BufferedIOBase):
    def __init__(self):
        self.frame = None
        self.condition = Condition()

    def write(self, buf):
        with self.condition:
            self.frame = buf
            self.condition.notify_all()


def make_handler(output):
    class StreamingHandler(server.BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path in ("/", "/index.html"):
                content = PAGE.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html")
                self.send_header("Content-Length", str(len(content)))
                self.end_headers()
                self.wfile.write(content)
            elif self.path == "/stream.mjpg":
                self.send_response(200)
                self.send_header("Age", "0")
                self.send_header("Cache-Control", "no-cache, private")
                self.send_header("Pragma", "no-cache")
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
                self.end_headers()
                try:
                    while True:
                        with output.condition:
                            output.condition.wait()
                            frame = output.frame
                        self.wfile.write(b"--FRAME\r\n")
                        self.send_header("Content-Type", "image/jpeg")
                        self.send_header("Content-Length", str(len(frame)))
                        self.end_headers()
                        self.wfile.write(frame)
                        self.wfile.write(b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self.send_error(404)

        def log_message(self, *args):
            pass

    return StreamingHandler


class StreamingServer(socketserver.ThreadingMixIn, server.HTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def make_tiles(sensor_w, sensor_h, grid, overlap):
    """ROI tiles (x, y, w, h) in full-sensor pixels covering the whole sensor in a grid x grid scan."""
    if grid <= 1:
        return [(0, 0, sensor_w, sensor_h)]
    tw = min(sensor_w, round(sensor_w / grid * (1 + overlap)))
    th = min(sensor_h, round(sensor_h / grid * (1 + overlap)))
    xs = [round(i * (sensor_w - tw) / (grid - 1)) for i in range(grid)]
    ys = [round(j * (sensor_h - th) / (grid - 1)) for j in range(grid)]
    return [(x, y, tw, th) for y in ys for x in xs]


def parse_detections(imx500, metadata, roi, threshold):
    """Returns a list of (label_index, score, (x, y, w, h)) in full-sensor pixels.

    The network only sees the ROI, so its boxes are relative to the ROI. Picamera2's
    convert_inference_coords assumes the whole sensor and gets this wrong with an ROI.
    """
    outputs = imx500.get_outputs(metadata, add_batch=True)
    if outputs is None:
        return None
    _, input_h = imx500.get_input_size()
    boxes, scores, classes = outputs[0][0], outputs[1][0], outputs[2][0]
    # Ultralytics IMX models give (x0, y0, x1, y1) in input pixels
    rx, ry, rw, rh = roi
    detections = []
    for (x0, y0, x1, y1), score, cls in zip(boxes / input_h, scores, classes):
        if score < threshold:
            continue
        box = tuple(float(v) for v in (rx + x0 * rw, ry + y0 * rh, (x1 - x0) * rw, (y1 - y0) * rh))
        detections.append((int(cls), float(score), box))
    return detections


def merge_duplicates(detections, radius=1.0):
    """The int8 model sometimes puts 2-4 slightly shifted boxes on one mine, and the NMS
    on the chip (IoU 0.7) keeps them all. Keep the most confident box and drop any box
    whose center is closer than radius x (size of a kept box) to a kept center."""
    if radius <= 0:
        return detections
    keep = []
    for cls, score, (x, y, w, h) in sorted(detections, key=lambda d: -d[1]):
        cx, cy = x + w / 2, y + h / 2
        if not any(
            k[0] == cls and np.hypot(cx - (kx + kw / 2), cy - (ky + kh / 2)) < radius * max(kw, kh)
            for k in keep
            for kx, ky, kw, kh in [k[2]]
        ):
            keep.append((cls, score, (x, y, w, h)))
    return keep


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--model", default="network.rpk")
    parser.add_argument("--labels", default="labels.txt")
    parser.add_argument("--threshold", type=float, default=0.4)
    parser.add_argument("--fps", type=int, default=15)
    parser.add_argument(
        "--stream", action="store_true", help="serve live video with boxes on --port"
    )
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument(
        "--size", default="640x480", help="video size, e.g. 1280x960 (only changes what you see)"
    )
    parser.add_argument(
        "--quality",
        default="high",
        choices=["low", "medium", "high", "very_high"],
        help="JPEG quality of the video stream",
    )
    parser.add_argument(
        "--log",
        help="append every detection as a JSON line to this file "
        "(center and image size in full-sensor pixels)",
    )
    parser.add_argument(
        "--grid",
        type=int,
        default=1,
        help="ROI scan: 1 = whole sensor (no ROI), 2 = 2x2 tiles of half the sensor, 3 = 3x3 ...",
    )
    parser.add_argument(
        "--overlap",
        type=float,
        default=0.1,
        help="extra size of each tile so mines on a tile border are not cut",
    )
    parser.add_argument(
        "--settle",
        type=int,
        default=1,
        help="frames to skip after changing the ROI (the change takes effect one frame later)",
    )
    parser.add_argument(
        "--merge",
        type=float,
        default=1.0,
        help="merge boxes whose centers are closer than this many box sizes (0 = off)",
    )
    args = parser.parse_args()
    width, height = (int(v) for v in args.size.lower().split("x"))

    with open(args.labels) as f:
        labels = [line.strip() for line in f if line.strip()]

    imx500 = IMX500(args.model)
    picam2 = Picamera2(imx500.camera_num)
    config = picam2.create_video_configuration(
        main={"size": (width, height)}, controls={"FrameRate": args.fps}, buffer_count=12
    )
    picam2.configure(config)

    # The full image is the sensor's active area; ScalerCrop is in pixel-array coordinates
    active_x, active_y, sensor_w, sensor_h = picam2.camera_properties["PixelArrayActiveAreas"][0]
    tiles = make_tiles(sensor_w, sensor_h, args.grid, args.overlap)
    view = {"crop": (0, 0, sensor_w, sensor_h)}  # part of the sensor shown in the main stream

    def to_main(x, y, w, h):
        cx, cy, cw, ch = view["crop"]
        sx, sy = width / cw, height / ch
        return int((x - cx) * sx), int((y - cy) * sy), int(w * sx), int(h * sy)

    latest = {"by_tile": {}, "tile": 0}  # newest detections of every tile, for drawing
    lock = Lock()

    if args.stream:
        import cv2
        from picamera2.encoders import MJPEGEncoder, Quality
        from picamera2.outputs import FileOutput

        def draw(request):
            with lock:
                detections = [d for ds in latest["by_tile"].values() for d in ds]
                tile = latest["tile"]
            with MappedArray(request, "main") as m:
                if len(tiles) > 1:
                    x, y, w, h = to_main(*tiles[tile])
                    cv2.rectangle(m.array, (x, y), (x + w, y + h), (255, 255, 0, 0), 1)
                for cls, score, box in detections:
                    x, y, w, h = to_main(*box)
                    name = labels[cls] if cls < len(labels) else str(cls)
                    cv2.rectangle(m.array, (x, y), (x + w, y + h), (0, 255, 0, 0), 2)
                    cv2.putText(
                        m.array,
                        f"{name} {score:.2f}",
                        (x, max(y - 6, 12)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (0, 255, 0, 0),
                        1,
                    )

        picam2.pre_callback = draw

    print("Loading the model onto the camera (first time can take a minute)...")
    imx500.show_network_fw_progress_bar()

    httpd = None
    if args.stream:
        output = StreamingOutput()
        picam2.start_recording(
            MJPEGEncoder(), FileOutput(output), quality=getattr(Quality, args.quality.upper())
        )
        httpd = StreamingServer(("", args.port), make_handler(output))
        import threading

        threading.Thread(target=httpd.serve_forever, daemon=True).start()
        print(f"Live video: open http://<pi-ip>:{args.port} in a browser")
    else:
        picam2.start()

    log = open(args.log, "a", buffering=1) if args.log else None  # noqa: SIM115
    if log:
        print(f"Logging detections to {args.log} (full-sensor image {sensor_w}x{sensor_h})")
    if len(tiles) > 1:
        print(
            f"ROI scan: {len(tiles)} tiles of {tiles[0][2]}x{tiles[0][3]} sensor px, "
            f"each analysed every {len(tiles) * (args.settle + 1)} frames"
        )

    tile = 0
    imx500.set_inference_roi_abs(tiles[tile])
    wait = args.settle + 1
    print("Running, Ctrl-C to stop")
    analysed, last_print, last_fps_time, recent = 0, 0.0, time.time(), []
    try:
        while True:
            metadata = picam2.capture_metadata()
            if "ScalerCrop" in metadata:
                cx, cy, cw, ch = metadata["ScalerCrop"]
                view["crop"] = (cx - active_x, cy - active_y, cw, ch)
            if wait > 0:  # the ROI just changed; this frame may still use the previous one
                wait -= 1
                continue
            roi = tiles[tile]
            detections = parse_detections(imx500, metadata, roi, args.threshold)
            if detections is None:
                continue
            detections = merge_duplicates(detections, args.merge)
            with lock:
                latest["by_tile"][tile] = detections
                latest["tile"] = tile
            if log and detections:
                t = time.time()
                for cls, score, (x, y, w, h) in detections:
                    log.write(
                        json.dumps(
                            {
                                "time_unix": round(t, 6),
                                "sensor_timestamp_ns": metadata.get("SensorTimestamp"),
                                "label": labels[cls] if cls < len(labels) else str(cls),
                                "conf": round(score, 3),
                                "center_px": [round(x + w / 2, 1), round(y + h / 2, 1)],
                                "box_px": [round(x, 1), round(y, 1), round(w, 1), round(h, 1)],
                                "image_size": [sensor_w, sensor_h],
                                "roi": list(roi),
                            }
                        )
                        + "\n"
                    )
            recent += [(tile, d) for d in detections]
            analysed += 1
            if len(tiles) > 1:
                tile = (tile + 1) % len(tiles)
                imx500.set_inference_roi_abs(tiles[tile])
                wait = args.settle
            now = time.time()
            if now - last_print >= 0.5:
                rate = analysed / (now - last_fps_time)
                analysed, last_fps_time, last_print = 0, now, now
                head = f"[{rate:4.1f} analyses/s" + (
                    f", tile {tile + 1}/{len(tiles)}]" if len(tiles) > 1 else "]"
                )
                if recent:
                    parts = [
                        f"{labels[c] if c < len(labels) else c} {s:.2f} at ({x + w / 2:.0f},{y + h / 2:.0f})"
                        + (f" t{tl + 1}" if len(tiles) > 1 else "")
                        for tl, (c, s, (x, y, w, h)) in recent
                    ]
                    print(head + " " + " | ".join(parts), flush=True)
                else:
                    print(head + " no mine", flush=True)
                recent = []
    except KeyboardInterrupt:
        pass
    finally:
        if log:
            log.close()
        if httpd:
            httpd.shutdown()
            picam2.stop_recording()
        else:
            picam2.stop()


if __name__ == "__main__":
    main()
