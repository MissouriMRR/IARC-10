"""Evaluate models on the simulated altitude test sets: mAP50 plus recall/precision at the live threshold."""

import sys
from pathlib import Path

from ultralytics import YOLO

SETS = Path(sys.argv[1])
MODELS = dict(arg.split("=", 1) for arg in sys.argv[2:])
CONF, IOU = 0.4, 0.5


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    return inter / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter + 1e-9)


print(f"{'condition':18} {'model':5} {'mAP50':>6} {'recall@0.4':>11} {'precision@0.4':>14}")
for cond in sorted(p for p in SETS.iterdir() if p.is_dir()):
    for name, weights in MODELS.items():
        model = YOLO(weights, task="detect")  # task needed for exported (e.g. IMX) models
        m = model.val(
            data=str(cond / "data.yaml"),
            imgsz=640,
            plots=False,
            verbose=False,
            project="/tmp/altval",
            name=f"{name}_{cond.name}",
            exist_ok=True,
        )
        tp = fn = fp = 0
        for img in sorted((cond / "images").iterdir()):
            gts = []
            for line in (cond / "labels" / (img.stem + ".txt")).read_text().split("\n"):
                if line.strip():
                    _, cx, cy, w, h = map(float, line.split())
                    gts.append(
                        [
                            (cx - w / 2) * 640,
                            (cy - h / 2) * 640,
                            (cx + w / 2) * 640,
                            (cy + h / 2) * 640,
                        ]
                    )
            preds = model.predict(str(img), imgsz=640, conf=CONF, verbose=False)[
                0
            ].boxes.xyxy.tolist()
            used = set()
            for g in gts:
                best = max(
                    ((iou(g, p), i) for i, p in enumerate(preds) if i not in used), default=(0, -1)
                )
                if best[0] >= IOU:
                    used.add(best[1])
                    tp += 1
                else:
                    fn += 1
            fp += len(preds) - len(used)
        print(
            f"{cond.name:18} {name:5} {m.box.map50:6.3f} {tp / max(1, tp + fn):11.3f} {tp / max(1, tp + fp):14.3f}   (TP {tp} FN {fn} FP {fp})",
            flush=True,
        )
