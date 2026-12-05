#!/usr/bin/env bash
# Export a trained model to the IMX500 (AI Camera) format and package it for the Pi.
#
#   export DATA=/path/to/datasets
#   bash vision/training/export_imx.sh $DATA/runs/robust2/weights/best.pt
#
# Output: <weights dir>/best_imx_model/ with packerOut.zip + labels.txt.
# On the Pi, turn packerOut.zip into the .rpk the camera loads (needs the imx500-tools package):
#   imx500-package -i packerOut.zip -o .        # -> network.rpk
#
# Gotchas found the hard way (WSL Ubuntu 24.04, Ultralytics 8.4.x, Python 3.12):
# - Needs Python 3.10-3.12 and `pip install "pulp<3"` (the IMX converter breaks with pulp 3).
# - Java "Failed to exec spawn helper": set JAVA_TOOL_OPTIONS below.
# - Calibration uses few images on purpose: with 32+ images the export ran out of memory on a 7 GB WSL
#   (killed, or the WSL service crashed). 12 images gave the same accuracy as 120 on our tests.
# - The int8 model puts 2-4 shifted boxes on one mine that the on-chip NMS (IoU 0.7) keeps: always merge them
#   (`merge_duplicates` in vision/tools/mine_live.py). With the merge, int8 matches FP32 (training/RESULTS.md).
set -euo pipefail
WEIGHTS="${1:?usage: export_imx.sh <best.pt>}"
: "${DATA:?set DATA to the datasets folder}"
CALIB="$DATA/imx_calib12"
export JAVA_TOOL_OPTIONS="-Djdk.lang.Process.launchMechanism=VFORK"

if [ ! -f "$CALIB/data.yaml" ]; then   # 12 calibration images: 4 Roboflow photos, 4 altitude mosaics, 4 mine-free crops
  python - "$DATA" "$CALIB" <<'PY'
import random, shutil, sys
from pathlib import Path
data, out = Path(sys.argv[1]), Path(sys.argv[2])
(out / "images").mkdir(parents=True, exist_ok=True); (out / "labels").mkdir(exist_ok=True)
rng = random.Random(0)
pools = [sorted((data / "IARC2026_split/train/images").glob("*")),
         sorted((data / "sim_small_mines/train").glob("*/images/*")),
         sorted((data / "neg_split/train/images").glob("*"))]
for pool in pools:
    for p in rng.sample(pool, 4):
        shutil.copy2(p, out / "images" / p.name)
        lab = p.parent.parent / "labels" / (p.stem + ".txt")
        (out / "labels" / (p.stem + ".txt")).write_text(lab.read_text() if lab.exists() else "")
(out / "data.yaml").write_text(f"path: {out.as_posix()}\ntrain: images\nval: images\n\nnc: 1\nnames:\n 0: mine\n")
print("calibration images:", len(list((out / "images").iterdir())))
PY
fi

rm -rf "$(dirname "$WEIGHTS")/best_imx_model"
python -c "from ultralytics import YOLO; print('EXPORTED:', YOLO('$WEIGHTS').export(format='imx', data='$CALIB/data.yaml', imgsz=640))"
