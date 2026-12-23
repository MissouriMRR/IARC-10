"""
Snapshot for checking detections: runs the model with the whole sensor (grid 1)
and with the 2x2 ROI scan (grid 2), then saves one full-image photo with every
detection drawn on it and prints the mine centers in full-sensor pixels.

    python3 roi_snapshot.py --model network.rpk --out snapshot.jpg
"""

import argparse
import json
from collections import defaultdict

import cv2
from mine_live import make_tiles, merge_duplicates, parse_detections
from picamera2 import Picamera2
from picamera2.devices import IMX500

COLORS = {1: (0, 255, 0), 2: (255, 80, 0)}  # BGR: grid 1 green, grid 2 blue


def run(imx, cam, tiles, frames_per_tile, threshold):
    """Returns detections per tile as (score, (x, y, w, h)) in full-sensor pixels."""
    found = defaultdict(list)
    for t, roi in enumerate(tiles):
        imx.set_inference_roi_abs(roi)
        cam.capture_metadata()  # ROI changes take effect one frame later
        for _ in range(frames_per_tile):
            d = merge_duplicates(
                parse_detections(imx, cam.capture_metadata(), roi, threshold) or []
            )
            found[t] += [(s, box) for _, s, box in d]
    return found


def cluster(dets, radius=60):
    """Merge repeated detections of the same object (several frames / tiles)."""
    groups = []
    for s, (x, y, w, h) in sorted(dets, key=lambda d: -d[0]):
        c = (x + w / 2, y + h / 2)
        for g in groups:
            if abs(g["c"][0] - c[0]) < radius and abs(g["c"][1] - c[1]) < radius:
                g["n"] += 1
                break
        else:
            groups.append(dict(c=c, box=(x, y, w, h), conf=s, n=1))  # noqa: C408
    return groups


def main():
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    p.add_argument("--model", default="network.rpk")
    p.add_argument("--out", default="snapshot.jpg")
    p.add_argument("--threshold", type=float, default=0.4)
    p.add_argument("--frames", type=int, default=8, help="frames analysed per tile")
    a = p.parse_args()

    imx = IMX500(a.model)
    cam = Picamera2(imx.camera_num)
    view_w, view_h = 2028, 1520
    cam.configure(
        cam.create_video_configuration(
            main={"size": (view_w, view_h), "format": "RGB888"},
            controls={"FrameRate": 15},
            buffer_count=6,
        )
    )
    imx.show_network_fw_progress_bar()
    cam.start()
    ax, ay, W, H = cam.camera_properties["PixelArrayActiveAreas"][0]
    for _ in range(100):
        if imx.get_outputs(cam.capture_metadata()) is not None:
            break

    req = cam.capture_request()
    photo = req.make_array("main").copy()
    cx, cy, cw, ch = req.get_metadata()["ScalerCrop"]
    req.release()
    cx, cy = cx - ax, cy - ay
    to_view = lambda x, y: (int((x - cx) * view_w / cw), int((y - cy) * view_h / ch))

    report = {"image_size": [W, H], "grid1": [], "grid2": []}
    for grid in (1, 2):
        tiles = make_tiles(W, H, grid, 0.1)
        found = run(imx, cam, tiles, a.frames, a.threshold)
        if grid == 2:
            for x, y, w, h in tiles:
                cv2.rectangle(photo, to_view(x, y), to_view(x + w, y + h), (0, 255, 255), 2)
        for g in cluster([d for ds in found.values() for d in ds]):
            x, y, w, h = g["box"]
            cv2.rectangle(photo, to_view(x, y), to_view(x + w, y + h), COLORS[grid], 3)
            cv2.circle(photo, to_view(*g["c"]), 8, COLORS[grid], -1)
            report[f"grid{grid}"].append(
                {
                    "center_px": [round(g["c"][0]), round(g["c"][1])],
                    "conf": round(g["conf"], 2),
                    "times_seen": g["n"],
                }
            )
    cam.stop()
    cv2.putText(
        photo,
        "green = whole image (grid 1)   blue = 2x2 ROI scan (grid 2)   yellow = tiles",
        (20, 40),
        cv2.FONT_HERSHEY_SIMPLEX,
        1.0,
        (255, 255, 255),
        2,
    )
    cv2.imwrite(a.out, photo)
    print(json.dumps(report, indent=1))


if __name__ == "__main__":
    main()
