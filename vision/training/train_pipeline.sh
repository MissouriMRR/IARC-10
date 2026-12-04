#!/usr/bin/env bash
# Rebuilds the mine detector lineage, one stage at a time:
#   yolo11n.pt -> prototype -> model-v1 -> model-v2 -> robust -> robust2
# Runs in a Linux/WSL venv with Python 3.10-3.12 and Ultralytics (NOT the project's Python 3.13 env, see README.md).
#
#   export DATA=/path/to/datasets        # where the inputs are and where generated data goes
#   bash vision/training/train_pipeline.sh split          # one stage (see the list at the bottom)
#   bash vision/training/train_pipeline.sh all            # everything, in order (~4-5 h on a laptop RTX GPU)
#
# Inputs expected in $DATA (from the team SharePoint, Software/Vision/Competition Datasets/IARC Mission 10):
#   roboflow_export/          the Roboflow "IARC 2026.v1i.yolov11" export, unzipped (train/images, train/labels)
#   originals/Mines/!Mines/   original full-resolution mine photos (the Roboflow export is 512x512 stretched)
#   originals/NoMines/!No Mines/
#   originals/negatives/<flight>/*.jpg   team aerial photos without mines (6 flights, see NEG_FLIGHTS)
# Outputs: datasets in $DATA, training runs in $RUNS (default: $DATA/runs).
#
# Notes:
# - Seeds are fixed, but GPU training is not bit-for-bit repeatable: expect metrics within ~1-2 points.
# - The original hard negatives were mined with three models (model-v1, prototype and A); this script uses
#   model-v1 and prototype only (A came from a separate experiment). Expect a slightly different hard-negative set.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
: "${DATA:?set DATA to the datasets folder}"
RUNS="${RUNS:-$DATA/runs}"
DEVICE="${DEVICE:-0}"
YOLO11N="${YOLO11N:-yolo11n.pt}"            # downloaded by Ultralytics if missing
NEG_FLIGHTS=(2025-05-31_sparrow_ODLC 2025-06-14_sparrow_mapping 2026-09-05_sparrow_set5
             2026-09-05_sparrow_set6 2026-09-07_sparrow_set7 2026-09-15_suas_zone1)
TEST_FLIGHTS=(2026-09-07_sparrow_set7 2026-09-15_suas_zone1)   # held out: never used for training
KEEP_IN_TRAIN=(IMG_2222 IMG_2223 IMG_2224 IMG_2225 IMG_2227 IMG_2228 IMG_2230 IMG_2231 IMG_2233
               IMG_2234 IMG_2235 IMG_2236 IMG_2237 IMG_2239 IMG_2240 IMG_2241 IMG_2242)  # train-2's 17 photos
ORIG=("$DATA/originals/Mines/!Mines" "$DATA/originals/NoMines/!No Mines")
SPLIT=$DATA/IARC2026_split
SIM=$DATA/sim_small_mines
TESTS=$DATA/altitude_tests
export PYTHONUNBUFFERED=1
w() { echo "$RUNS/$1/weights/best.pt"; }

train() {   # train <name> <start weights> <data yaml> <epochs> [extra args]
  local name=$1 model=$2 data=$3 epochs=$4; shift 4
  yolo detect train model="$model" data="$data" imgsz=640 epochs="$epochs" batch=16 device="$DEVICE" seed=0 \
    project="$RUNS" name="$name" exist_ok=True plots=True "$@"
}

yaml_list() {   # yaml_list <out.yaml> <val dirs (space separated)> -- <train dirs...>
  local out=$1 val=$2; shift 3
  { echo "train:"; for d in "$@"; do echo "  - $d"; done
    echo "val:"; for d in $val; do echo "  - $d"; done
    printf "\nnc: 1\nnames:\n 0: mine\n"; } > "$out"
}

stage_split() {        # 340 photos -> train/valid/test by source photo (all augmented copies stay together)
  python "$HERE/dataset/split_by_source.py" --src "$DATA/roboflow_export" --dst "$SPLIT" --keep-in-train "${KEEP_IN_TRAIN[@]}"
}

stage_prototype() {           # prototype: COCO yolo11n -> mines (100 epochs, ~11 min)
  train prototype "$YOLO11N" "$SPLIT/data.yaml" 100 cache=ram
  yolo detect val model="$(w prototype)" data="$SPLIT/data.yaml" split=test imgsz=640 plots=False
}

stage_tests() {        # simulated altitude test sets from the TEST split + degraded versions
  python "$HERE/altitude/make_altitude_test.py" --split "$SPLIT/test" --roboflow-labels "$DATA/roboflow_export/train/labels" \
    --originals "${ORIG[@]}" --out "$TESTS/clean" --altitudes 10 15 20 --rois 1 0.5 0.25 --count 40
  local C=(h15ft_roi0.5 h15ft_roi1 h20ft_roi0.5 h20ft_roi1)
  for L in medium harsh; do
    python "$HERE/altitude/degrade_test_sets.py" --src "$TESTS/clean" --dst "$TESTS/$L" --level $L --conds "${C[@]}"
  done
  python "$HERE/altitude/degrade_unseen.py" --src "$TESTS/clean" --dst "$TESTS/unseen" --conds "${C[@]}"
  python "$HERE/altitude/degrade_third.py" --src "$TESTS/clean" --dst "$TESTS/third" --conds "${C[@]}"
}

stage_model_v1() {  # model-v1: prototype + simulated 10-22 ft mosaics (train/valid splits only)
  for S in train valid; do
    if [ $S = train ]; then A=(10 12 15 18 20 22); N=100; SEED=1; else A=(12 15 20); N=30; SEED=2; fi
    python "$HERE/altitude/make_altitude_test.py" --split "$SPLIT/$S" --roboflow-labels "$DATA/roboflow_export/train/labels" \
      --originals "${ORIG[@]}" --out "$SIM/$S" --altitudes "${A[@]}" --rois 1 0.5 --count $N --seed $SEED
  done
  yaml_list "$SIM/data.yaml" "$SPLIT/valid/images $(ls -d "$SIM"/valid/*/images | tr '\n' ' ')" -- \
    "$SPLIT/train/images" $(ls -d "$SIM"/train/*/images)
  train model-v1 "$(w prototype)" "$SIM/data.yaml" 100 patience=30 cache=ram flipud=0.5
}

stage_model_v2() {    # model-v2: + mine-free aerial crops (hard negatives = crops that fooled earlier models)
  local P=(); for f in "${NEG_FLIGHTS[@]}"; do P+=("$DATA/originals/negatives/$f"); done
  python "$HERE/negatives/make_negative_crops.py" --photos "${P[@]}" --out "$DATA/negatives_crops" --altitudes 15 20 --crops-per-photo 6
  python "$HERE/negatives/count_false_alarms.py" --crops "$DATA/negatives_crops" --hard "$DATA/hard_negatives" \
    small=$(w model-v1) prototype=$(w prototype)
  python "$HERE/negatives/split_negatives.py" --crops "$DATA/negatives_crops" --hard "$DATA/hard_negatives" \
    --out "$DATA/neg_split" --test-flights "${TEST_FLIGHTS[@]}" --easy 500
  sed "s#^val:#  - $DATA/neg_split/train/images\nval:#" "$SIM/data.yaml" > "$SIM/data_hardneg.yaml"
  train model-v2 "$(w model-v1)" "$SIM/data_hardneg.yaml" 60 patience=20 cache=False workers=4 flipud=0.5
}

stage_robust() { # robust: + one degraded copy of every training image (blur, motion, color, noise, JPEG)
  python "$HERE/altitude/degrade_train_copies.py" --out "$DATA/degraded_train" \
    "$SPLIT/train/images" $(ls -d "$SIM"/train/*/images) "$DATA/neg_split/train/images"
  local extra; extra=$(ls -d "$DATA"/degraded_train/*/images | sed 's#^#  - #' | sed ':a;N;$!ba;s#\n#\\n#g')
  sed "s#^val:#$extra\nval:#" "$SIM/data_hardneg.yaml" > "$SIM/data_robust.yaml"
  train robust "$(w model-v2)" "$SIM/data_robust.yaml" 60 patience=20 cache=False workers=4 flipud=0.5
}

stage_robust2() { # robust2: degraded copies from two families (classic + lens/sensor effects)
  python "$HERE/altitude/degrade_train_copies.py" --family mix --seed 321 --out "$DATA/degraded_train2" \
    "$SPLIT/train/images" $(ls -d "$SIM"/train/*/images) "$DATA/neg_split/train/images"
  sed 's#/degraded_train/#/degraded_train2/#' "$SIM/data_robust.yaml" > "$SIM/data_robust2.yaml"
  train robust2 "$(w robust)" "$SIM/data_robust2.yaml" 60 patience=20 cache=False workers=4 flipud=0.5
}

stage_eval() {         # Pi-style scoring (duplicate merge, center rule, thresholds 0.3-0.6) + false alarms
  python "$HERE/altitude/deploy_eval.py" --cache "$RUNS/deploy_preds_fp32.json" \
    --sets "$TESTS/clean" "$TESTS/medium" "$TESTS/harsh" "$TESTS/unseen" "$TESTS/third" \
    --neg "$DATA/neg_split/test" --neg-limit 1452 \
    model_v2=$(w model-v2) robust=$(w robust) robust2=$(w robust2)
}

case "${1:-}" in
  split|prototype|tests|model_v1|model_v2|robust|robust2|eval) "stage_$1" ;;
  all) for s in split prototype tests model_v1 model_v2 robust robust2 eval; do
         echo "=== stage $s $(date +%T)"; "stage_$s"; done ;;
  *) echo "usage: DATA=... $0 {split|prototype|tests|model_v1|model_v2|robust|robust2|eval|all}"; exit 1 ;;
esac
