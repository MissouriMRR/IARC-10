"""
Make degraded copies of training folders (blur, motion blur, color, exposure, noise,
JPEG; strength picked at random per image from mild/medium/harsh) so the model also
learns from camera-like images. Labels are copied unchanged.

--family classic: degrade_test_sets.py effects only (robust)
--family mix:     half classic, half degrade_unseen.py effects (robust2)

    python degrade_train_copies.py --out degraded_train folderA/images folderB/images ...
"""

import argparse
import random
import sys
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).parent))
from degrade_test_sets import LEVELS, degrade
from degrade_unseen import degrade as degrade_unseen


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--out", required=True)
    ap.add_argument("--seed", type=int, default=123)
    ap.add_argument("--family", default="classic", choices=("classic", "mix"))
    ap.add_argument("folders", nargs="+", help="images folders (labels next to them in ../labels)")
    a = ap.parse_args()
    rng = random.Random(a.seed)
    out = Path(a.out)
    for i, folder in enumerate(map(Path, a.folders)):
        dst = out / f"{i:02d}_{folder.parent.name}"
        (dst / "images").mkdir(parents=True, exist_ok=True)
        (dst / "labels").mkdir(parents=True, exist_ok=True)
        n = 0
        for img in sorted(folder.iterdir()):
            if img.suffix.lower() not in (".jpg", ".jpeg", ".png"):
                continue
            im = cv2.imread(str(img))
            if im is None:
                continue
            if a.family == "mix" and rng.random() < 0.5:
                im = degrade_unseen(im, rng)
            else:
                im = degrade(im, LEVELS[rng.choice(list(LEVELS))], rng)
            cv2.imwrite(str(dst / "images" / (img.stem + "_deg.jpg")), im)
            lab = folder.parent / "labels" / (img.stem + ".txt")
            (dst / "labels" / (img.stem + "_deg.txt")).write_text(
                lab.read_text() if lab.exists() else ""
            )
            n += 1
        print(f"{folder}: {n} degraded copies -> {dst}", flush=True)


if __name__ == "__main__":
    main()
