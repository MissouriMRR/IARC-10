"""
Evaluate models the way they are used on the Pi: duplicate merge (same rule as
vision/tools/mine_live.py merge_duplicates) and scoring by mine center, at several
confidence thresholds. Also counts false alarms on mine-free crops.

A detection is right if its center falls inside the mine box grown by 25% (one detection per mine).
Predictions are cached (conf >= 0.2), so new thresholds or reruns are instant; int8 models
(IMX emulator, ~3.5 s/image) are only run once.

    python deploy_eval.py --cache preds.json --sets test_sets_medium test_sets_harsh \
        --neg neg_split/test --neg-limit 300 robust=best.pt robust_int8=best_imx_model
"""

import argparse
import json
import random
from pathlib import Path

import numpy as np
from ultralytics import YOLO

THRESHOLDS = (0.3, 0.4, 0.5, 0.6)


def merge(dets, radius=1.0):
    keep = []
    for d in sorted(dets, key=lambda d: -d[4]):
        c = ((d[0] + d[2]) / 2, (d[1] + d[3]) / 2)
        if not any(
            np.hypot(c[0] - (q[0] + q[2]) / 2, c[1] - (q[1] + q[3]) / 2)
            < radius * max(q[2] - q[0], q[3] - q[1])
            for q in keep
        ):
            keep.append(d)
    return keep


def gts(label, size):
    g = []
    if label.exists():
        for l in label.read_text().split("\n"):
            if l.strip():
                _, cx, cy, w, h = map(float, l.split())
                g.append(
                    [
                        (cx - w / 2) * size[0],
                        (cy - h / 2) * size[1],
                        (cx + w / 2) * size[0],
                        (cy + h / 2) * size[1],
                    ]
                )
    return g


def score(preds, items, thr):
    tp = fn = fp = 0
    for img, G in items:
        P = merge([p for p in preds[img] if p[4] >= thr])
        hit, used = set(), set()
        for i, p in sorted(enumerate(P), key=lambda t: -t[1][4]):
            c = ((p[0] + p[2]) / 2, (p[1] + p[3]) / 2)
            for j, g in enumerate(G):
                gw, gh = (g[2] - g[0]) * 0.25, (g[3] - g[1]) * 0.25
                if (
                    j not in hit
                    and g[0] - gw <= c[0] <= g[2] + gw
                    and g[1] - gh <= c[1] <= g[3] + gh
                ):
                    hit.add(j)
                    used.add(i)
                    break
        tp += len(hit)
        fn += len(G) - len(hit)
        fp += len(P) - len(used)
    return tp, fn, fp


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--cache", required=True)
    ap.add_argument(
        "--sets", nargs="*", default=[], help="folders of condition folders (images/ + labels/)"
    )
    ap.add_argument("--neg", help="mine-free crops folder (images/)")
    ap.add_argument("--neg-limit", type=int, default=300)
    ap.add_argument("models", nargs="+", help="name=weights")
    a = ap.parse_args()
    cache = Path(a.cache)
    preds = json.loads(cache.read_text()) if cache.exists() else {}

    groups = {}  # group name -> list of image paths
    for s in map(Path, a.sets):
        for cond in sorted(p for p in s.iterdir() if p.is_dir()):
            groups[f"{s.name}/{cond.name}"] = sorted(str(p) for p in (cond / "images").iterdir())
    if a.neg:
        negs = sorted(str(p) for p in (Path(a.neg) / "images").iterdir())
        random.Random(0).shuffle(negs)
        groups["negatives"] = sorted(negs[: a.neg_limit])
    all_imgs = [p for g in groups.values() for p in g]

    for spec in a.models:
        name, weights = spec.split("=", 1)
        done = preds.setdefault(name, {})
        todo = [p for p in all_imgs if p not in done]
        if todo:
            print(f"predicting {name}: {len(todo)} images", flush=True)
            m = YOLO(weights, task="detect")
            for k, p in enumerate(todo):
                r = m.predict(p, imgsz=640, conf=0.2, verbose=False)[0]
                done[p] = [b + [c] for b, c in zip(r.boxes.xyxy.tolist(), r.boxes.conf.tolist())]
                if k % 50 == 49:
                    cache.write_text(json.dumps(preds))
            cache.write_text(json.dumps(preds))

    names = [s.split("=", 1)[0] for s in a.models]
    print(f"\n{'group':32} {'model':14}" + "".join(f"   thr {t:.1f} R/P" for t in THRESHOLDS))
    for gname, imgs in groups.items():
        if gname == "negatives":
            continue
        items = [
            (p, gts(Path(p).parent.parent / "labels" / (Path(p).stem + ".txt"), (640, 640)))
            for p in imgs
        ]
        for n in names:
            cells = []
            for t in THRESHOLDS:
                tp, fn, fp = score(preds[n], items, t)
                cells.append(f"   {tp / max(1, tp + fn):.2f}/{tp / max(1, tp + fp):.2f}  ")
            print(f"{gname:32} {n:14}" + "".join(cells), flush=True)
    if "negatives" in groups:
        imgs = groups["negatives"]
        print(f"\nfalse alarms on {len(imgs)} mine-free crops (% of frames with >= 1, after merge)")
        for n in names:
            cells = []
            for t in THRESHOLDS:
                k = sum(1 for p in imgs if merge([d for d in preds[n][p] if d[4] >= t]))
                cells.append(f"   thr {t:.1f}: {100 * k / len(imgs):4.1f}%")
            print(f"{n:14}" + "".join(cells))


if __name__ == "__main__":
    main()
