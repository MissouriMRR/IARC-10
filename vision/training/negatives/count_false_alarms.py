"""
Run models on mine-free crops and count false alarms; copy the crops that fool a
model into a "hard negatives" folder for the next training.

    python count_false_alarms.py --crops crops --hard hard_negatives small=best.pt prototype=other.pt
"""

import argparse
import shutil
from pathlib import Path

from ultralytics import YOLO


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--crops", required=True)
    ap.add_argument("--hard", required=True)
    ap.add_argument("--conf", type=float, default=0.4)
    ap.add_argument("models", nargs="+", help="name=weights")
    a = ap.parse_args()
    images = sorted((Path(a.crops) / "images").iterdir())
    hard = Path(a.hard)
    (hard / "images").mkdir(parents=True, exist_ok=True)
    (hard / "labels").mkdir(parents=True, exist_ok=True)
    fooled = set()
    for spec in a.models:
        name, weights = spec.split("=", 1)
        model = YOLO(weights, task="detect")
        total, with_fa = 0, 0
        for r in model.predict(
            str(Path(a.crops) / "images"), imgsz=640, conf=a.conf, stream=True, verbose=False
        ):
            k = len(r.boxes)
            total += k
            if k:
                with_fa += 1
                fooled.add(Path(r.path).name)
        print(
            f"{name}: {total} false alarms on {len(images)} mine-free images "
            f"({total / len(images):.3f} per image, {with_fa / len(images):.1%} of images have at least one)",
            flush=True,
        )
    for f in fooled:
        shutil.copy2(Path(a.crops) / "images" / f, hard / "images" / f)
        (hard / "labels" / (Path(f).stem + ".txt")).write_text("")
    print(f"{len(fooled)} hard negatives copied to {hard}")


if __name__ == "__main__":
    main()
