"""
Split a Roboflow YOLO export (everything in train/) into train/valid/test by
source photo, so the augmented copies of one photo never land in different
splits.

Photos listed with --keep-in-train never go to valid/test (use it for photos a
model has already been trained on, so the test set stays unseen).

Usage:
    python split_by_source.py --src <roboflow export> --dst <new folder> \
        --keep-in-train IMG_2222 IMG_2223 ...
"""

import argparse
import random
import re
import shutil
from collections import defaultdict
from pathlib import Path


def source_name(stem):
    # IMG_2525_jpeg.rf.<hash> -> IMG_2525
    return re.sub(r"_(jpe?g|png|heic)$", "", stem.split(".rf.")[0], flags=re.IGNORECASE)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--src", required=True)
    parser.add_argument("--dst", required=True)
    parser.add_argument("--valid", type=float, default=0.1)
    parser.add_argument("--test", type=float, default=0.1)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--keep-in-train", nargs="*", default=[])
    args = parser.parse_args()

    src, dst = Path(args.src), Path(args.dst)
    if dst.exists() and any(dst.iterdir()):
        raise SystemExit(f"{dst} already exists and is not empty")

    groups = defaultdict(list)
    for image in sorted((src / "train" / "images").iterdir()):
        groups[source_name(image.stem)].append(image)

    def has_mine(name):
        label = src / "train" / "labels" / (groups[name][0].stem + ".txt")
        return label.exists() and label.read_text().strip() != ""

    keep = set(args.keep_in_train)
    rng = random.Random(args.seed)
    split_of = {name: "train" for name in keep if name in groups}
    # split positives and negatives separately so every split gets both
    for positive in (True, False):
        names = sorted(n for n in groups if n not in keep and has_mine(n) == positive)
        rng.shuffle(names)
        n_test = round(len(names) * args.test)
        n_valid = round(len(names) * args.valid)
        for i, name in enumerate(names):
            split_of[name] = "test" if i < n_test else "valid" if i < n_test + n_valid else "train"

    counts = defaultdict(lambda: [0, 0, 0])
    for name, split in split_of.items():
        for image in groups[name]:
            label = src / "train" / "labels" / (image.stem + ".txt")
            for kind, path in (("images", image), ("labels", label)):
                out = dst / split / kind
                out.mkdir(parents=True, exist_ok=True)
                if path.exists():
                    shutil.copy2(path, out / path.name)
            counts[split][0] += 1
        counts[split][1] += 1
        counts[split][2] += 0 if has_mine(name) else 1

    (dst / "data.yaml").write_text(
        f"path: {dst.resolve().as_posix()}\n"
        "train: train/images\nval: valid/images\ntest: test/images\n\n"
        "nc: 1\nnames:\n 0: mine\n"
    )
    for split in ("train", "valid", "test"):
        images, sources, negatives = counts[split]
        print(f"{split:5}: {sources} source photos ({negatives} without mines), {images} images")
    leaked = keep & {n for n, s in split_of.items() if s != "train"}
    print("kept in train:", len(keep & set(groups)), "| leaked to valid/test:", len(leaked))


if __name__ == "__main__":
    main()
