"""
Held-out degradation: camera effects that degrade_test_sets.py / degrade_train_copies.py never
produce, so a model trained on those copies cannot have memorised them. Gives a fairer estimate
of how robust robust really is.

Each image gets, with random strength (seeded):
- defocus blur with a disk kernel (out-of-focus lens, not Gaussian)
- resolution loss: shrink then enlarge (sensor binning / ISP smoothing)
- rolling-shutter shear (rows shifted progressively, drone moving fast)
- vignetting (dark corners)
- gamma / contrast change (ISP tone curve, haze)
- chromatic shift (red and blue planes moved by a pixel or two)
- Poisson (shot) noise, stronger in dark scenes

Labels are copied unchanged (shear is at most a few px, inside the label tolerance).

    python degrade_unseen.py --src test_sets --dst test_sets_unseen --conds h15ft_roi1 h20ft_roi1
"""

import argparse
import random
import shutil
from pathlib import Path

import cv2
import numpy as np


def disk_kernel(r):
    k = np.zeros((2 * r + 1, 2 * r + 1), np.float32)
    cv2.circle(k, (r, r), r, 1.0, -1)
    return k / k.sum()


def degrade(img, rng):
    h, w = img.shape[:2]
    out = img.astype(np.float32)
    r = rng.randint(0, 2)
    if r:
        out = cv2.filter2D(out, -1, disk_kernel(r))
    f = rng.uniform(0.5, 0.9)
    out = cv2.resize(
        cv2.resize(out, (int(w * f), int(h * f)), interpolation=cv2.INTER_AREA),
        (w, h),
        interpolation=cv2.INTER_LINEAR,
    )
    shear = rng.uniform(-4, 4)  # px of horizontal shift from top to bottom row
    m = np.float32([[1, shear / h, -shear / 2], [0, 1, 0]])
    out = cv2.warpAffine(out, m, (w, h), borderMode=cv2.BORDER_REFLECT)
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
    d = ((xx - w / 2) ** 2 + (yy - h / 2) ** 2) / ((w / 2) ** 2 + (h / 2) ** 2)
    out *= (1 - rng.uniform(0.1, 0.4) * d)[..., None]
    gamma, contrast = rng.uniform(0.7, 1.4), rng.uniform(0.7, 1.1)
    out = 255 * (np.clip(out, 0, 255) / 255) ** gamma
    out = (out - out.mean()) * contrast + out.mean()
    s = rng.randint(0, 2)
    if s:
        out[..., 0] = np.roll(out[..., 0], s, axis=1)  # blue
        out[..., 2] = np.roll(out[..., 2], -s, axis=0)  # red
    peak = rng.uniform(20, 80)  # photons per gray level / 255 -> lower = noisier
    nrng = np.random.default_rng(rng.randint(0, 2**31))
    out = nrng.poisson(np.clip(out, 0, 255) / 255 * peak) / peak * 255
    return np.clip(out, 0, 255).astype(np.uint8)


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--src", required=True)
    ap.add_argument("--dst", required=True)
    ap.add_argument("--seed", type=int, default=7)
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
