# Training results (lab notebook)

Chronological notes of every experiment, oldest first. For the short version (which model, why, how to use it)
read [README.md](README.md). Summary of where things ended:

- **Model on the Pi: robust2** (`vision/models/pi_imx500/mine_detector_robust2.rpk`), int8, threshold 0.4,
  duplicate merge on.
- Simulated tests only: recall 0.97-0.99 at 15/20 ft (clean), 0.85-0.99 with harsh degradations; ~1% of frames with
  a false alarm on two held-out flights.
- On the Pi (bench): 15 analyses/s, no throttling over 12 min; the light-green mine is found, an olive one is not.
- Model names were changed before upload (prototype was "My", model-v1 "small-mines", model-v2 "small-neg",
  robust/robust2 "small-robust"/"small-robust2"). "A" is a side experiment.
- Models A, prototype, model-v1, model-v2 and robust below are intermediate steps; their weights are not in the repo.

---

## Simulated flight-altitude test (2026-11-12)

Built with `make_altitude_test.py` from the 32 test-split photos (originals +
Roboflow labels), 40 mosaics of 640x640 per condition, evaluated with
`eval_altitude.py` (PyTorch weights, not the int8 IMX export).
"ROI 1/2" = the chip sees half the sensor width and height (a quarter of the area).

## Recall / precision at conf 0.4, IoU 0.5

| Condition | Ground per frame | Mine size (px) | A recall / precision | prototype recall / precision |
|---|---|---|---|---|
| 20 ft, full image | 8.1 x 6.1 m | 9 x 12 | 0.30 / 0.53 | 0.42 / 0.71 |
| 15 ft, full image | 6.1 x 4.6 m | 12 x 16 | 0.83 / 0.90 | 0.85 / 0.95 |
| 20 ft, ROI 1/2 | 4.0 x 3.0 m | 18 x 26 | 0.97 / 0.95 | 0.96 / 0.98 |
| 15 ft, ROI 1/2 | 3.0 x 2.3 m | 24 x 33 | 1.00 / 0.97 | 0.99 / 0.96 |
| 20 ft, ROI 1/4 | 2.0 x 1.5 m | 35 x 51 | 1.00 / 0.85 | 0.98 / 0.93 |
| 15 ft, ROI 1/4 | 1.5 x 1.1 m | 39 x 59 | 1.00 / 0.86 | 1.00 / 0.88 |

(10 ft full = same ground as 20 ft ROI 1/2; 10 ft ROI 1/2 = 20 ft ROI 1/4.)

## Low-confidence candidates on the full image (for a two-stage "pre-detection")

A candidate counts if it lands on the mine (IoU > 0.1).

| Condition | Model | conf 0.10: mines hit | false candidates / image |
|---|---|---|---|
| 20 ft full | A | 78% | 3.1 |
| 20 ft full | prototype | 77% | 1.1 |
| 15 ft full | A | 97% | 1.7 |
| 15 ft full | prototype | 94% | 0.9 |

## Takeaways

- The model needs the mine to be about **18 x 25 px or larger** to be reliable.
- 20 ft with the full image does not work (30-42% recall); 15 ft full image is borderline (~84%).
- A 1/2 ROI fixes both altitudes (~96-100% recall).
- Two-stage pre-detection is viable at 15 ft (94-97% of mines produce a candidate), weaker at 20 ft (~78%).
- prototype has fewer false alarms than A in almost every condition.

## Caveats (results are optimistic)

- Clean phone photos downscaled: no motion blur, no AI Camera noise/ISP, no int8 quantization.
- Mines are packed much denser than in the real field (photo mosaics).
- Photo scale estimated from the mine's box size (~124 mm long side), so altitudes are approximate (about +/-10%).

## Small-mine model (2026-11-16)

`runs/detect/model-v1/weights/best.pt`: fine-tuned from prototype (100 epochs, flipud 0.5) on the 828
original train images + 1200 simulated mosaics (train photos only, 10-22 ft, full image and ROI 1/2).

| Condition | model-v1: recall / precision | prototype: recall / precision |
|---|---|---|
| 20 ft, full image | **1.00 / 0.99** | 0.42 / 0.71 |
| 15 ft, full image | **1.00 / 0.98** | 0.85 / 0.95 |
| 20 ft, ROI 1/2 | 1.00 / 0.97 | 0.96 / 0.98 |
| 15 ft, ROI 1/2 | 1.00 / 0.97 | 0.99 / 0.96 |

Original Roboflow test split (no simulation): model-v1 mAP50 0.981 / mAP50-95 0.707 vs prototype 0.980 / 0.661,
so it did not get worse on regular photos.

Caveat: train and test mosaics come from the same simulator (different photos, same rendering),
so these numbers are very optimistic. Must be confirmed with real AI Camera images from the air.

## Realistic degradation (2026-11-24)

`degrade_test_sets.py` adds lens blur, motion blur, color cast, exposure, sensor noise and JPEG to the
altitude test sets. int8 = IMX export (calibrated with only 3 images), run with the ONNX IMX emulator.
Recall / precision at conf 0.4.

| Condition | model-v1 | model-v1 int8 | prototype | prototype int8 |
|---|---|---|---|---|
| medium, 15 ft ROI 1/2 | 0.90 / 0.95 | 0.89 / 0.50 | 0.81 / 0.94 | 0.81 / 0.48 |
| medium, 20 ft ROI 1/2 | 0.86 / 0.96 | 0.67 / 0.39 | 0.59 / 0.82 | 0.53 / 0.37 |
| medium, 15 ft full | 0.80 / 0.95 | 0.53 / 0.40 | 0.25 / 0.61 | 0.16 / 0.22 |
| medium, 20 ft full | 0.68 / 0.95 | 0.41 / 0.41 | 0.05 / 0.31 | 0.03 / 0.13 |
| harsh, 15 ft ROI 1/2 | 0.65 / 0.88 | 0.63 / 0.48 | 0.55 / 0.83 | 0.55 / 0.54 |
| harsh, 20 ft ROI 1/2 | 0.71 / 0.95 | 0.56 / 0.41 | 0.37 / 0.78 | 0.34 / 0.39 |
| harsh, 15 ft full | 0.55 / 0.91 | 0.35 / 0.37 | 0.11 / 0.51 | 0.07 / 0.19 |
| harsh, 20 ft full | 0.41 / 0.82 | 0.24 / 0.34 | 0.02 / 0.22 | 0.01 / 0.08 |

- model-v1 is much more robust than prototype once mines are small (full image).
- int8 exports lose most of the precision (many false alarms) -> re-export with a real calibration set.

## False alarms on real mine-free aerial crops (2026-11-24)

6492 crops of the team's flight photos (6 flights), cut to the AI Camera footprint at 15/20 ft, conf 0.4:
A 0.17 per image (10.2% of images), model-v1 0.21 (10.1%), prototype 0.27 (14.4%).
Fooled crops (1636, vegetation, bright leaves, shadows) are in `sharepoint-datasets/hard_negatives`.

## model-v2: model-v1 + hard negatives (2026-11-24)

`runs/detect/model-v2/weights/best.pt`: fine-tuned from model-v1 (60 epochs) with the same data plus
1004 hard negatives + 500 random mine-free crops from 4 flights (`vision/training/negatives/split_negatives.py`).
Flights 2026-09-07 set7 and 2026-09-15 suas_zone1 were held out (never seen in training).

False alarms on the 1452 held-out crops (conf 0.4):

| Model | per image | images with >= 1 |
|---|---|---|
| model-v1 | 0.638 | 25.6% |
| prototype | 0.463 | 23.1% |
| A | 0.302 | 17.1% |
| **model-v2** | **0.005** | **0.5%** |

Finding mines did not get worse: altitude tests (clean) ~1.00 recall for both; realistic medium/harsh
recall about the same (+/- 3 pts) with fewer false alarms in most conditions. Original Roboflow test split:
model-v2 mAP50 0.969 / mAP50-95 0.661 vs model-v1 0.981 / 0.707 (small drop on close-up photos).

int8 IMX export (12 calibration images): the int8 "false alarms" are almost all duplicate boxes on real
mines (2-4 slightly shifted/squashed boxes per mine that the on-chip NMS at IoU 0.7 keeps), plus small box
offsets that fail IoU 0.5 on 12-20 px mines. Merging boxes whose centers are closer than 1 box size
(`merge_duplicates` in `vision/tools/mine_live.py`, `--merge 1.0`) makes int8 match FP32.
Scored by center (detection center inside the mine box grown 25%), medium degradation:

| Condition | FP32 recall / precision | int8 raw | int8 + merge |
|---|---|---|---|
| 15 ft, ROI 1/2 | 0.89 / 0.98 | 0.89 / 0.51 | 0.89 / 0.98 |
| 20 ft, ROI 1/2 | 0.85 / 0.98 | 0.85 / 0.48 | 0.85 / 0.98 |
| 15 ft, full | 0.81 / 0.97 | 0.79 / 0.58 | 0.79 / 0.97 |
| 20 ft, full | 0.74 / 0.98 | 0.70 / 0.64 | 0.70 / 0.96 |

Center error of matched int8 detections: median ~1 px, 90th percentile ~2-5 px (at 640 input).
Calibration size was not the cause. Exports with 32+ calibration images run out of memory in WSL (7 GB).

## robust: model-v2 + camera-like degraded copies (2026-11-24)

`runs/detect/robust/weights/best.pt`: fine-tuned from model-v2 (60 epochs) with the same data plus a
degraded copy of every training image (`degrade_train_copies.py`, level mild/medium/harsh at random).

Recall / precision at conf 0.4 (FP32):

| Condition | model-v2 | robust |
|---|---|---|
| medium, 15 ft ROI 1/2 | 0.88 / 0.97 | **1.00 / 0.98** |
| medium, 20 ft ROI 1/2 | 0.84 / 0.98 | **0.99 / 0.98** |
| medium, 15 ft full | 0.81 / 0.96 | **0.99 / 0.98** |
| medium, 20 ft full | 0.71 / 0.94 | **0.94 / 0.97** |
| harsh, 15 ft ROI 1/2 | 0.61 / 0.93 | **0.94 / 0.98** |
| harsh, 20 ft ROI 1/2 | 0.69 / 0.97 | **0.99 / 0.97** |
| harsh, 15 ft full | 0.57 / 0.90 | **0.94 / 0.94** |
| harsh, 20 ft full | 0.45 / 0.83 | **0.84 / 0.91** |

- Clean altitude tests unchanged (~1.00). False alarms on held-out flights 0.7% of frames (model-v2 0.5%).
- Original test split: mAP50 0.983 / mAP50-95 0.707 (model-v2 0.969 / 0.661).
- Caveat: training and test degradation come from the same generator (different images and random draws),
  so the gain on degraded tests is optimistic. Confirm with real AI Camera images from the flight day.

## Deploy-style evaluation: thresholds, unseen degradation, robust2 (2026-11-25)

`deploy_eval.py` scores the way the Pi works: duplicate merge (radius 1.0), a hit = detection center inside the
mine box grown 25%. Raw tables: `deploy_eval_fp32*.txt`, `deploy_eval_int8*.txt`.

Test families (40 images per condition, 15/20 ft, ROI 1/2 and full):
- medium / harsh: `degrade_test_sets.py` (same generator as robust training copies)
- unseen: `degrade_unseen.py` (disk defocus, resolution loss, rolling-shutter shear, vignetting, gamma, chromatic
  shift, shot noise). Held out for robust; **used in training for robust2**.
- third: `degrade_third.py` (haze, clipped highlights, sharpening halos, nearest-neighbour aliasing, posterization,
  row noise, hot pixels). Held out for every model. Turned out mild (model-v2 already gets 0.81-0.98).

**robust2** = robust fine-tuned 60 epochs with one degraded copy per training image, half classic,
half unseen family (`degrade_train_copies.py --family mix`, `degraded_train2`). Model files: `vision/models/pi_imx500/mine_detector_robust2.*`.

Recall at conf 0.4 (precision 0.93-1.00 everywhere):

| Test | model-v2 FP32 | robust FP32 / int8 | robust2 FP32 / int8 |
|---|---|---|---|
| clean, 20 ft full | 1.00 | 1.00 / 0.98 | 0.99 / 0.97 |
| harsh, 20 ft full | 0.54 | 0.90 / 0.88 | 0.90 / 0.85 |
| unseen, 20 ft ROI 1/2 | 0.37 | 0.48 / 0.52 | 0.98 / 0.96 (trained on it) |
| unseen, 20 ft full | 0.22 | 0.26 / 0.24 | 0.76 / 0.69 (trained on it) |
| third, 15 ft full | 0.88 | 0.90 / 0.89 | 0.93 / 0.88 |
| third, 20 ft full | 0.81 | 0.91 / 0.84 | 0.94 / 0.84 |
| false alarms, held-out flights | 0.5% | 0.7% / 0.7% | 0.2% / 1.0% |

(int8 false alarms use 300 crops, so 0.7% vs 1.0% is 2 vs 3 frames.)
Original test split: robust mAP50 0.983 / R 0.948; robust2 0.972 / 0.933 (about 2 mines, noise).

Findings:
- robust only partly generalises: on the unseen family it drops to 0.26-0.52 (model-v2 0.22-0.39).
- robust2 learns the unseen family without losing anything elsewhere; on the third (held-out) family it is
  equal or slightly better than robust. It covers more camera failure modes, so it is the new first choice.
- Threshold: keep 0.4. In int8, 0.3/0.4/0.5 give the same result; 0.6 loses mines on full-image 20 ft
  (e.g. harsh 0.88 -> 0.56 for robust).
- All degradation is still simulated; real AI Camera images from the flight day are the real test.
