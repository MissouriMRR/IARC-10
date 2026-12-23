"""
Split mine-free crops by flight: some flights are kept only for testing (so the
false-alarm count stays fair after training on hard negatives); from the other
flights take every hard negative plus some random easy crops for training.

    python split_negatives.py --crops crops --hard hard_negatives --out neg_split \
        --test-flights 2026-09-07_sparrow_set7 2026-09-15_suas_zone1 --easy 500
"""

import argparse
import random
import shutil
from pathlib import Path


def copy(img, dst):
    shutil.copy2(img, dst / "images" / img.name)
    (dst / "labels" / (img.stem + ".txt")).write_text("")


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--crops", required=True)
    ap.add_argument("--hard", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--test-flights", nargs="+", required=True)
    ap.add_argument("--easy", type=int, default=500, help="random non-hard crops added to train")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    out = Path(a.out)
    for s in ("train", "test"):
        for d in ("images", "labels"):
            (out / s / d).mkdir(parents=True, exist_ok=True)
    hard = {p.name for p in (Path(a.hard) / "images").iterdir()}
    is_test = lambda p: any(p.name.startswith(f + "_") for f in a.test_flights)
    crops = sorted((Path(a.crops) / "images").iterdir())
    test = [p for p in crops if is_test(p)]
    train_hard = [p for p in crops if not is_test(p) and p.name in hard]
    easy = [p for p in crops if not is_test(p) and p.name not in hard]
    random.Random(a.seed).shuffle(easy)
    for p in test:
        copy(p, out / "test")
    for p in train_hard + easy[: a.easy]:
        copy(p, out / "train")
    (out / "test" / "data.yaml").write_text(
        f"path: {(out / 'test').resolve().as_posix()}\ntrain: images\nval: images\n\nnc: 1\nnames:\n 0: mine\n"
    )
    print(f"test: {len(test)} crops from {a.test_flights}")
    print(f"train: {len(train_hard)} hard + {min(a.easy, len(easy))} easy")


if __name__ == "__main__":
    main()
