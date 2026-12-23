"""
Build simulated AI Camera views at a given flight altitude (and optional ROI)
from the original full-resolution phone photos + the Roboflow labels.

How it works:
- each photo's scale (meters per pixel) is estimated from its labeled mines,
  assuming the long side of a mine's box is ~124 mm (PFM-1 is 119 x 64 mm;
  the box of a rotated mine is 119-130 mm on its long side)
- the camera at altitude h sees W x H meters of ground (AI Camera FOV
  ~67.1 x 52.9 deg); with an ROI fraction r it sees r*W x r*H
- that ground is squashed into the 640x640 model input, exactly like the
  camera does, so photos are resized to that pixels-per-meter and tiled into
  640x640 mosaics (a phone photo covers much less ground than the camera)

Output: one YOLO dataset per condition, e.g. out/h20ft_roi0.5/{images,labels}
"""

import argparse
import math
import os
import random
import re
from pathlib import Path

import numpy as np
import pillow_heif
from PIL import Image, ImageOps

pillow_heif.register_heif_opener()

FT = 0.3048
HFOV, VFOV = math.radians(67.1), math.radians(52.9)
MINE_BOX_LONG_M = 0.124
SIZE = 640


def source_name(stem):
    return re.sub(r"_(jpe?g|png|heic)$", "", stem.split(".rf.")[0], flags=re.IGNORECASE)


def load_sources(split_dir, roboflow_labels, originals):
    names = sorted({source_name(Path(n).stem) for n in os.listdir(split_dir / "images")})
    label_of = {}
    for f in os.listdir(roboflow_labels):
        label_of.setdefault(source_name(Path(f).stem), roboflow_labels / f)
    orig_of = {p.stem: p for d in originals for p in d.iterdir()}
    # Each photo is shrunk right after loading (full-size photos do not fit in
    # memory together) so a mine is ~100 px long: still more detail than any
    # condition needs (~75 px at 10 ft with a 1/4 ROI), and tiling gets much faster.
    # Meters per pixel come from the mines; photos without mines use the median.
    sources, orig_mpp = [], []
    for n in names:
        img = ImageOps.exif_transpose(Image.open(orig_of[n])).convert("RGB")
        w, h = img.size
        boxes = []
        for line in label_of[n].read_text().split("\n"):
            p = line.split()
            if len(p) == 5:
                _, cx, cy, bw, bh = map(float, p)
                boxes.append((cx * w, cy * h, bw * w, bh * h))
        if boxes:
            mpp = MINE_BOX_LONG_M / float(np.median([max(b[2], b[3]) for b in boxes]))
            orig_mpp.append(mpp)
            f = min(1.0, 100 * mpp / MINE_BOX_LONG_M)
        else:
            mpp, f = None, 0.3  # scale fixed below, once the median is known
        img = img.resize((round(w * f), round(h * f)), Image.LANCZOS)
        boxes = [(cx * f, cy * f, bw * f, bh * f) for cx, cy, bw, bh in boxes]
        sources.append(dict(name=n, img=img, boxes=boxes, mpp=mpp / f if mpp else None, shrink=f))  # noqa: C408
    median = float(np.median(orig_mpp))
    for s in sources:
        if s["mpp"] is None:
            s["mpp"] = median / s["shrink"]
    return sources


def make_condition(sources, out, altitude_ft, roi, count, seed):
    h_m = altitude_ft * FT
    ground_w = 2 * h_m * math.tan(HFOV / 2) * roi
    ground_h = 2 * h_m * math.tan(VFOV / 2) * roi
    ppm_x, ppm_y = SIZE / ground_w, SIZE / ground_h  # model-input pixels per meter
    rng = random.Random(seed)
    (out / "images").mkdir(parents=True, exist_ok=True)
    (out / "labels").mkdir(parents=True, exist_ok=True)
    mine_sizes = []
    for k in range(count):
        canvas = Image.new("RGB", (SIZE, SIZE))
        labels = []
        y = 0
        while y < SIZE:
            x, row_h = 0, 0
            while x < SIZE:
                s = rng.choice(sources)
                img, boxes = s["img"], s["boxes"]
                w, h = img.size
                # random 90-degree rotation / flip so tiles vary
                rot = rng.choice([0, 90, 180, 270])
                flip = rng.random() < 0.5
                tile = img.rotate(rot, expand=True)
                tw0, th0 = tile.size
                tboxes = []
                for b in boxes:
                    cx, cy, bw, bh = b
                    w_cur, h_cur = w, h
                    for _ in range(
                        rot // 90
                    ):  # PIL rotates counter-clockwise: (x, y) -> (y, w - x)
                        cx, cy, bw, bh = cy, w_cur - cx, bh, bw
                        w_cur, h_cur = h_cur, w_cur
                    tboxes.append((cx, cy, bw, bh))
                if flip:
                    tile = tile.transpose(Image.FLIP_LEFT_RIGHT)
                    tboxes = [(tw0 - cx, cy, bw, bh) for cx, cy, bw, bh in tboxes]
                sx, sy = ppm_x * s["mpp"], ppm_y * s["mpp"]
                tw, th = max(1, round(tw0 * sx)), max(1, round(th0 * sy))
                tile = tile.resize((tw, th), Image.LANCZOS)
                canvas.paste(tile, (x, y))
                for cx, cy, bw, bh in tboxes:
                    x1, y1 = x + (cx - bw / 2) * sx, y + (cy - bh / 2) * sy
                    x2, y2 = x + (cx + bw / 2) * sx, y + (cy + bh / 2) * sy
                    cx1, cy1, cx2, cy2 = max(0, x1), max(0, y1), min(SIZE, x2), min(SIZE, y2)
                    if cx2 <= cx1 or cy2 <= cy1:
                        continue
                    if (cx2 - cx1) * (cy2 - cy1) < 0.6 * (x2 - x1) * (y2 - y1):
                        continue
                    labels.append(
                        (
                            (cx1 + cx2) / 2 / SIZE,
                            (cy1 + cy2) / 2 / SIZE,
                            (cx2 - cx1) / SIZE,
                            (cy2 - cy1) / SIZE,
                        )
                    )
                    mine_sizes.append((x2 - x1, y2 - y1))
                x += tw
                row_h = max(row_h, th)
            y += row_h
        name = f"alt{altitude_ft}_roi{roi}_{k:03d}"
        canvas.save(out / "images" / f"{name}.jpg", quality=95)
        (out / "labels" / f"{name}.txt").write_text(
            "".join(f"0 {a:.6f} {b:.6f} {c:.6f} {d:.6f}\n" for a, b, c, d in labels)
        )
    ms = np.array(mine_sizes)
    return dict(  # noqa: C408
        ground_m=(round(ground_w, 2), round(ground_h, 2)),
        mines=len(ms),
        median_box_px=(float(np.median(ms[:, 0])), float(np.median(ms[:, 1]))),
    )


def main():
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    p.add_argument(
        "--split",
        required=True,
        help="split folder whose sources to use (e.g. .../IARC2026_split/test)",
    )
    p.add_argument("--roboflow-labels", required=True)
    p.add_argument("--originals", nargs="+", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--altitudes", nargs="+", type=float, default=[15, 20])
    p.add_argument("--rois", nargs="+", type=float, default=[1.0, 0.5])
    p.add_argument("--count", type=int, default=60)
    p.add_argument("--seed", type=int, default=0)
    a = p.parse_args()
    sources = load_sources(Path(a.split), Path(a.roboflow_labels), [Path(o) for o in a.originals])
    print(f"{len(sources)} sources, {sum(1 for s in sources if s['boxes'])} with mines")
    out = Path(a.out)
    for alt in a.altitudes:
        for roi in a.rois:
            cond = out / f"h{alt:g}ft_roi{roi:g}"
            info = make_condition(sources, cond, alt, roi, a.count, a.seed)
            (cond / "data.yaml").write_text(
                f"path: {cond.resolve().as_posix()}\ntrain: images\nval: images\n\nnc: 1\nnames:\n 0: mine\n"
            )
            print(
                f"{cond.name}: ground {info['ground_m']} m, {info['mines']} mines, median box {info['median_box_px'][0]:.1f} x {info['median_box_px'][1]:.1f} px"
            )


if __name__ == "__main__":
    main()
