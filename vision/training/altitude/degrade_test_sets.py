"""
Make the simulated altitude test sets look more like real AI Camera frames
from a moving drone, so the results are less optimistic.

Each image gets, with random strength (seeded, so runs are repeatable):
- lens softness (small Gaussian blur)
- motion blur in a random direction (drone moving / vibrating)
- color cast and exposure change (white balance, sun/shade)
- sensor noise
- JPEG compression

Labels are copied unchanged (none of these move the mines).

    python degrade_test_sets.py --src test_sets --dst test_sets_realistic --level medium
"""

import argparse
import random
import shutil
from pathlib import Path

import cv2
import numpy as np

LEVELS = {
    #          lens sigma   motion px   color gain   exposure    noise sigma   jpeg quality
    "mild": dict(  # noqa: C408
        lens=(0.0, 0.6), motion=(0, 3), gain=0.06, expo=(0.85, 1.15), noise=(1, 4), jpeg=(80, 95)
    ),
    "medium": dict(  # noqa: C408
        lens=(0.3, 1.0), motion=(1, 6), gain=0.10, expo=(0.7, 1.25), noise=(2, 7), jpeg=(65, 90)
    ),
    "harsh": dict(  # noqa: C408
        lens=(0.6, 1.5), motion=(3, 10), gain=0.15, expo=(0.55, 1.35), noise=(4, 12), jpeg=(50, 80)
    ),
}


def motion_kernel(length, angle_deg):
    k = np.zeros((length, length), np.float32)
    k[length // 2, :] = 1.0
    rot = cv2.getRotationMatrix2D((length / 2 - 0.5, length / 2 - 0.5), angle_deg, 1.0)
    k = cv2.warpAffine(k, rot, (length, length))
    return k / max(k.sum(), 1e-6)


def degrade(img, p, rng):
    out = img.astype(np.float32)
    sigma = rng.uniform(*p["lens"])
    if sigma > 0.05:
        out = cv2.GaussianBlur(out, (0, 0), sigma)
    length = rng.randint(*p["motion"])
    if length >= 2:
        out = cv2.filter2D(out, -1, motion_kernel(length, rng.uniform(0, 180)))
    gains = np.array([1 + rng.uniform(-p["gain"], p["gain"]) for _ in range(3)], np.float32)
    out = out * gains * rng.uniform(*p["expo"])
    out = out + np.random.default_rng(rng.randint(0, 2**31)).normal(
        0, rng.uniform(*p["noise"]), out.shape
    )
    out = np.clip(out, 0, 255).astype(np.uint8)
    ok, enc = cv2.imencode(".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, rng.randint(*p["jpeg"])])  # noqa: RUF059
    return cv2.imdecode(enc, cv2.IMREAD_COLOR)


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--src", required=True)
    ap.add_argument("--dst", required=True)
    ap.add_argument("--level", default="medium", choices=LEVELS)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--conds", nargs="*", help="only these condition folders (default: all)")
    a = ap.parse_args()
    src, dst = Path(a.src), Path(a.dst)
    rng = random.Random(a.seed)
    for cond in sorted(
        p for p in src.iterdir() if p.is_dir() and (not a.conds or p.name in a.conds)
    ):
        out = dst / cond.name
        (out / "images").mkdir(parents=True, exist_ok=True)
        shutil.copytree(cond / "labels", out / "labels", dirs_exist_ok=True)
        for f in sorted((cond / "images").iterdir()):
            cv2.imwrite(
                str(out / "images" / f.name), degrade(cv2.imread(str(f)), LEVELS[a.level], rng)
            )
        (out / "data.yaml").write_text(
            f"path: {out.resolve().as_posix()}\ntrain: images\nval: images\n\nnc: 1\nnames:\n 0: mine\n"
        )
        print(f"{cond.name}: {len(list((out / 'images').iterdir()))} images")


if __name__ == "__main__":
    main()
