"""
Third, test-only degradation family. Neither degrade_test_sets.py (classic) nor degrade_unseen.py
uses these effects, so they stay held out for robust2 (trained on classic + unseen).

Each image gets, with random strength (seeded):
- haze / fog: blend towards a bright gray-blue (low sun, dust, humidity)
- overexposure with highlight clipping (bright sun on light ground)
- over-sharpening halos (unsharp mask, aggressive ISP)
- aliasing: shrink with nearest neighbour, enlarge back (no smoothing, jagged edges)
- posterization: fewer gray levels (banding)
- row noise (fixed-pattern horizontal stripes) and a few hot pixels

No geometric change, so labels are copied unchanged.

    python degrade_third.py --src test_sets --dst test_sets_third --conds h15ft_roi1 h20ft_roi1
"""

import argparse
import random
import shutil
from pathlib import Path

import cv2
import numpy as np


def degrade(img, rng):
    h, w = img.shape[:2]
    nrng = np.random.default_rng(rng.randint(0, 2**31))
    out = img.astype(np.float32)
    haze = rng.uniform(0.05, 0.25)
    out = out * (1 - haze) + np.array([200, 190, 180], np.float32) * haze  # BGR, slightly blue
    out = np.clip(out * rng.uniform(1.0, 1.25), 0, 255)  # clipped highlights
    amount = rng.uniform(0.5, 1.2)
    out = np.clip(
        out + amount * (out - cv2.GaussianBlur(out, (0, 0), rng.uniform(1.0, 2.0))), 0, 255
    )
    f = rng.uniform(0.6, 0.85)
    small = cv2.resize(out, (int(w * f), int(h * f)), interpolation=cv2.INTER_NEAREST)
    out = cv2.resize(small, (w, h), interpolation=cv2.INTER_NEAREST)
    step = rng.choice([8, 12, 16])
    out = np.round(out / step) * step
    out = out + nrng.normal(0, rng.uniform(2, 6), (h, 1, 1))  # row stripes
    hot = nrng.random((h, w)) < rng.uniform(0.0005, 0.002)
    out[hot] = 255
    return np.clip(out, 0, 255).astype(np.uint8)


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--src", required=True)
    ap.add_argument("--dst", required=True)
    ap.add_argument("--seed", type=int, default=11)
    ap.add_argument("--conds", nargs="*")
    a = ap.parse_args()
    rng = random.Random(a.seed)
    src, dst = Path(a.src), Path(a.dst)
    for cond in sorted(
        p for p in src.iterdir() if p.is_dir() and (not a.conds or p.name in a.conds)
    ):
        out = dst / cond.name
        (out / "images").mkdir(parents=True, exist_ok=True)
        shutil.copytree(cond / "labels", out / "labels", dirs_exist_ok=True)
        for f in sorted((cond / "images").iterdir()):
            cv2.imwrite(str(out / "images" / f.name), degrade(cv2.imread(str(f)), rng))
        (out / "data.yaml").write_text(
            f"path: {out.resolve().as_posix()}\ntrain: images\nval: images\n\nnc: 1\nnames:\n 0: mine\n"
        )
        print(f"{cond.name}: {len(list((out / 'images').iterdir()))} images")


if __name__ == "__main__":
    main()
