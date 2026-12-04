# Mine detector training (Pi AI Camera model)

How the YOLO11n mine detector for the Raspberry Pi AI Camera (Sony IMX500) was made, how to rebuild it and
how it was tested. The resulting model is `vision/models/pi_imx500/mine_detector_robust2.rpk`
(+ the `.pt` it was exported from). Every number below is in [RESULTS.md](RESULTS.md).

> **Status:** all accuracy numbers come from **simulated** images (real photos shrunk to flight altitude).
> There are no real aerial AI Camera images yet. The first flight day should collect them (`vision/tools/FLIGHT_DAY.md`).

## Why a new model

The AI Camera runs the network on the sensor chip, in int8, and only accepts YOLOv8n / YOLO11n detection models
(no OBB, no larger models). The earlier model (`train-2`) was trained on 17 photos. At 15-20 ft a PFM-1 mine is only
~9-16 px wide at the model's 640x640 input, which models trained on close-up photos miss.

## The models, in order

Each model starts from the previous one and adds one kind of training data. Only one runs on the camera.

| Model | Starts from | Adds | What it fixed (simulated tests) |
|---|---|---|---|
| prototype | `yolo11n.pt` (COCO) | the team's 340 Roboflow photos | recognises a mine: test precision 0.98 / recall 0.93 (train-2: 0.84 / 0.68) |
| model-v1 | prototype | photos shrunk to 10-22 ft (mosaics) | finds tiny mines: 20 ft full image recall 0.42 -> 1.00 |
| model-v2 | model-v1 | mine-free aerial crops from 4 team flights | false alarms on grass of 2 unseen flights: 25.6% -> 0.5% of frames |
| robust | model-v2 | a degraded copy of every image (blur, motion, color, noise, JPEG) | harsh images, 20 ft full image: recall 0.54 -> 0.90 |
| **robust2** | robust | a second kind of degradation (defocus, resolution loss, shear, vignetting, shot noise) | holds up on degradations it never saw; same false-alarm rate |

Earlier names (old notes, chat, the team's SharePoint runs): prototype = `My`, model-v1 = `small-mines`,
model-v2 = `small-neg`, robust = `small-robust`, robust2 = `small-robust2`.

**robust2** (int8, on the chip, threshold 0.4, duplicate merge on): recall 0.97-0.99 on clean 15/20 ft tests and
0.85-0.99 on harshly degraded ones; false alarms on held-out flights ~1% of frames.

## What to know before using it

- **Use threshold 0.4.** In int8, 0.3, 0.4 and 0.5 give the same results; 0.6 starts missing mines.
- **Merge duplicate boxes.** The int8 model puts 2-4 slightly shifted boxes on one mine, and the on-chip NMS
  (IoU 0.7) keeps them. Merge boxes whose centers are closer than one box size: `merge_duplicates` in
  `vision/tools/mine_live.py`. With it, int8 matches the full-precision model (center error ~1 px).
- **Altitude:** 15 ft with the whole sensor works; at 20 ft use a 2x2 ROI scan (`--grid 2`, mines look 2x bigger).
- **Mine color:** trained on the light-green mines of the Roboflow set. A darker, olive mine was **not detected**
  in a bench test (`pi_tests/README.md`): it needs its own training photos if the competition uses it.
- Bench tests on the Pi: [pi_tests/README.md](pi_tests/README.md) (live detection, photo timing, 12 min endurance).

## Environment (separate from the project's)

The project needs Python >= 3.13.5, but the IMX export only works on **Python 3.10-3.12**. Train and export in a
separate venv, e.g. WSL Ubuntu 24.04:

```bash
python3 -m venv ~/iarc-venv && . ~/iarc-venv/bin/activate
pip install ultralytics "pulp<3"          # CUDA PyTorch comes with it on a GPU machine
```

Used: Ultralytics 8.4.193, PyTorch 2.15, RTX 5050 laptop GPU, WSL with 7 GB RAM.

## Data (not in the repo)

From the team SharePoint (`Software/Vision/Competition Datasets/IARC Mission 10/2025-2026`):

| Folder in `$DATA` | What |
|---|---|
| `roboflow_export/` | `IARC 2026.v1i.yolov11` export: 340 photos x 3 augmented copies, 512x512, class `mine` ([dataset/ROBOFLOW_EXPORT.txt](dataset/ROBOFLOW_EXPORT.txt)) |
| `originals/Mines/!Mines`, `originals/NoMines/!No Mines` | the full-resolution originals of those photos (used to make the altitude mosaics) |
| `originals/negatives/<flight>/` | mine-free aerial photos from 6 team flights; `2026-09-07_sparrow_set7` and `2026-09-15_suas_zone1` are held out for testing |

The split is **by source photo** (the 3 augmented copies of a photo stay in the same split), seed 0, and the 17
photos of the old `train-2` model are forced into train, so the test split is unseen by both.

## Rebuild

```bash
export DATA=/path/to/datasets
bash vision/training/train_pipeline.sh all       # or one stage: split, prototype, tests, model_v1, model_v2,
                                                 # robust, robust2, eval
bash vision/training/export_imx.sh $DATA/runs/robust2/weights/best.pt
```

About 4-5 h on a laptop GPU. Seeds are fixed but GPU training is not bit-exact; expect metrics within 1-2 points.
Then copy `packerOut.zip` to the Pi and run `imx500-package -i packerOut.zip -o .` to get the `.rpk`.

## Scripts

| Path | What it does |
|---|---|
| `train_pipeline.sh` | All stages above, with the exact settings used |
| `export_imx.sh` | IMX export (int8, 12 calibration images) with the workarounds it needs |
| `dataset/split_by_source.py` | Train/valid/test split by source photo |
| `dataset/convert_obb_to_detect.py` | Converts an OBB-labelled dataset (the old train-2 data) to plain boxes |
| `altitude/make_altitude_test.py` | Shrinks the original photos to a given altitude / ROI and tiles them into 640x640 mosaics with labels |
| `altitude/degrade_test_sets.py` | Camera-like degradation (blur, motion, color, noise, JPEG) at mild / medium / harsh |
| `altitude/degrade_unseen.py`, `degrade_third.py` | Two other degradation families, used as held-out tests |
| `altitude/degrade_train_copies.py` | Degraded copies of training folders (`--family classic` or `mix`) |
| `altitude/eval_altitude.py` | mAP50 + recall/precision per altitude condition |
| `altitude/deploy_eval.py` | Scores models the way the Pi uses them: duplicate merge, hit = center inside the mine box (+25%), thresholds 0.3-0.6, false alarms |
| `negatives/make_negative_crops.py` | Cuts mine-free aerial photos to the AI Camera footprint at 15/20 ft |
| `negatives/count_false_alarms.py` | Counts false alarms on those crops and saves the ones that fool a model |
| `negatives/split_negatives.py` | Splits the crops by flight (held-out test flights) |
| `pi_tests/` | Bench tests on the Pi and the stills/endurance test script |

## Limits and next steps

1. Collect real AI Camera images at 10/15/20 ft on the flight day, label them and retrain; check the simulated numbers.
2. Photos of the olive mine (if used in competition), on several backgrounds and heights.
3. Calibrate the camera with a chessboard (`vision/tools/camera_calibration_datasheet.yaml` is datasheet values).
