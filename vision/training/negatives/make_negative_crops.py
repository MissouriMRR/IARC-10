"""
Cut aerial photos with no IARC mines (team flight days) into model-input-sized
crops that match what the AI Camera sees at a given altitude, so they can be
used as negative examples ("this is not a mine") and to count false alarms.

Photo altitude comes from camera.json / geo.txt next to the photos when present
(--default-altitude otherwise). The photo camera's horizontal FOV is assumed
(--photo-hfov), so scales are approximate.

    python make_negative_crops.py --photos <folders> --out crops --altitudes 15 20
"""

import argparse
import json
import math
import random
from pathlib import Path

from PIL import Image

FT = 0.3048
CAM_HFOV, CAM_VFOV = math.radians(67.1), math.radians(52.9)  # AI Camera
SIZE = 640


def photo_altitudes(folder):
    alts = {}
    cj = folder / "camera.json"
    if cj.exists():
        for name, info in json.loads(cj.read_text()).items():
            alts[name] = float(info["altitude"])
    gt = folder / "geo.txt"
    if gt.exists():
        for line in gt.read_text().splitlines()[1:]:
            p = line.split()
            if len(p) >= 4:
                alts[p[0]] = float(p[3])
    return alts


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--photos", nargs="+", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument(
        "--altitudes",
        nargs="+",
        type=float,
        default=[15, 20],
        help="simulated AI Camera altitude (ft)",
    )
    ap.add_argument(
        "--photo-hfov",
        type=float,
        default=73.0,
        help="assumed horizontal FOV of the photo camera (deg)",
    )
    ap.add_argument(
        "--default-altitude", type=float, default=45.0, help="photo altitude (m) when no metadata"
    )
    ap.add_argument("--crops-per-photo", type=int, default=6)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    rng = random.Random(a.seed)
    out = Path(a.out)
    (out / "images").mkdir(parents=True, exist_ok=True)
    (out / "labels").mkdir(parents=True, exist_ok=True)
    n = 0
    for folder in map(Path, a.photos):
        alts = photo_altitudes(folder)
        photos = sorted(
            p for p in folder.iterdir() if p.suffix.lower() in (".jpg", ".jpeg", ".png")
        )
        for p in photos:
            img = Image.open(p).convert("RGB")
            w, h = img.size
            alt = alts.get(p.name, a.default_altitude)
            m_per_px = 2 * alt * math.tan(math.radians(a.photo_hfov) / 2) / w
            for ft in a.altitudes:
                h_m = ft * FT
                gw, gh = (
                    2 * h_m * math.tan(CAM_HFOV / 2),
                    2 * h_m * math.tan(CAM_VFOV / 2),
                )  # ground seen by the AI Camera
                cw, ch = round(gw / m_per_px), round(gh / m_per_px)
                if cw > w or ch > h or cw < 32:
                    continue
                for _ in range(a.crops_per_photo):
                    x, y = rng.randint(0, w - cw), rng.randint(0, h - ch)
                    crop = img.crop((x, y, x + cw, y + ch)).resize(
                        (SIZE, SIZE), Image.LANCZOS
                    )  # squash like the camera
                    name = f"{folder.name}_{p.stem}_{ft:g}ft_{x}_{y}"
                    crop.save(out / "images" / f"{name}.jpg", quality=92)
                    (out / "labels" / f"{name}.txt").write_text("")
                    n += 1
        print(
            f"{folder.name}: {len(photos)} photos, altitude {min(alts.values()) if alts else a.default_altitude:.0f}"
            f"-{max(alts.values()) if alts else a.default_altitude:.0f} m",
            flush=True,
        )
    (out / "data.yaml").write_text(
        f"path: {out.resolve().as_posix()}\ntrain: images\nval: images\n\nnc: 1\nnames:\n 0: mine\n"
    )
    print(f"{n} crops in {out}")


if __name__ == "__main__":
    main()
