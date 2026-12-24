# IARC-10 Vision — Mine Detection

## Layout

| Path | What it is |
| --- | --- |
| `Cameras/baseCamera.py` | Camera interface, plus pixel → ground (lat, lon) projection using the camera's FOV, mount offset and mount rotation. |
| `Cameras/RPICamera/` | The Pi's IMX500 camera: on-sensor inference with `models/pi_imx500/mine_detector.rpk`. Config: `config.json`. Optional H.264 recording with `start_video()` (needs `videoRes`). |
| `Cameras/FakeCamera/` | Laptop stand-in for `RPICamera`: no hardware, real frame timing, random mines with int8-like duplicate boxes. |
| `Cameras/MrrsimCamera/` | The MRRSim camera (`-a` runs): frames streamed from the sim, YOLO on the host with `models/sim_yolo/mine_v11s_2026-02-16.pt` (needs `uv run --extra vision`). Config: `airsim_config.json`. |
| `common/` | Shared types (`Detection`, `Image`, ...), `drone_coordinates.py` (the projection math), `mine_voting.py` (the multi-frame vote), `pi_stats.py` (Pi temperature / throttling / CPU). |
| `BIGVISIONCLASS.py` | `Vision.scan()`: burst capture + vote + geolocation. Not wired into the flight states yet (they do single-shot detection). |
| `models/` | `pi_imx500/` (Pi: `mine_detector.rpk` + `labels.txt`) and `sim_yolo/` (sim: `mine_v11s_2026-02-16.pt`). The two are different models. `pi_imx500/mine_detector_robust2.rpk` (+ `.pt`) is a newer Pi model, not used by the flight code yet: see `training/README.md`. |
| `tests/` | Bench and hardware scripts, plus the off-Pi tests (see the end of this file). |
| `training/` | How the `robust2` Pi model was trained, exported and tested (simulated altitude tests, false alarms, Pi bench tests). Runs in a separate Python 3.10-3.12 env, not the project's. |
| `tools/` | Standalone Pi scripts for the new model: live view, detection log, 2x2 ROI scan, snapshot. |

Start picks and opens the camera, before arming: `MrrsimCamera` for `-a` runs, otherwise `RPICamera`.

## The other READMEs in short

- [`training/README.md`](training/README.md): how the `robust2` Pi model was built (5 models, each adding one kind of
  data: altitude, mine-free grass, camera degradations) and its simulated results. Use threshold 0.4 and merge
  duplicate boxes; an olive mine was not detected, and there are no real aerial AI Camera images yet.
- [`training/pi_tests/README.md`](training/pi_tests/README.md): bench tests of `robust2` on the Pi Zero 2 W: live
  detection, photo timing and a 12-minute endurance run (15 analyses/s, no throttling).
- [`tools/README.md`](tools/README.md): how to copy the model to the Pi and run the live view, detection log, 2x2 ROI
  scan and snapshot scripts, and the coordinate convention they log in.

## AI Camera notes (measured on the Pi Zero 2 W)

- Photos: a 2028x1520 still from the running stream takes ~0.2 s and the model keeps ~14.4 analyses/s;
  4056x3040 forces the sensor's full mode and drops the model to 2.7/s, so don't use it while detecting.
  Indoors, ~1 MB per 2028x1520 JPEG on textured ground.
- Video: 1280x960 H.264 on the `lores` stream (`RPICamera.start_video`) did not slow the model; ~0.3 GB/h on a
  still scene, up to ~1.8 GB/h moving.
- Timing: `SensorTimestamp` is `CLOCK_MONOTONIC`; frames reach Python ~45 ms after it (~105 ms when the loop
  also writes files). Start-up (Python + camera + model upload) is ~20 s, the first upload after boot ~1 min.
- ROI: with `set_inference_roi_abs`, `convert_inference_coords` ignores the ROI (boxes off by up to ~1000 px);
  convert as `sensor = roi_x + relative * roi_w` (see `tools/mine_live.py`). ROI changes apply one frame later.
- Clock: the Pi has no clock battery; without internet its wall clock can be wrong. Check `date` before flying.
- Power: the Pi rebooted once while uploading the model and once lost the camera until the ribbon was reseated.
  Use a solid 5 V supply and check `vcgencmd get_throttled` (0x0 = fine, also in `common/pi_stats.py`).

# Raspberry Pi Setup

## 1. Install system packages

```bash
sudo apt update
sudo apt install python3-picamera2 python3-libcamera cmake python3-dev
```

## 2. Install uv

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
source $HOME/.local/bin/env
```

## 2.5. Setup the Camera Firmware

Setup the camera firmware.

```bash
sudo apt update && sudo apt full-upgrade
sudo apt install imx500-all
sudo reboot
```

## 3. Clone the repo

```bash
git clone https://github.com/MissouriMRR/IARC-10.git
cd IARC-10
```

## 4. Check which Python has picamera2

```bash
python3 --version
python3 -c "import picamera2; print('ok')"
```

If that fails, try:

```bash
python3.13 -c "import picamera2; print('ok')"
python3.12 -c "import picamera2; print('ok')"
```

Use whichever version succeeds — call it `python3.X` below.

## 5. Match the project Python version to the system

Open `pyproject.toml` and set `requires-python` to the version from step 4:

```toml
requires-python = "==3.X.Y"
```

Update `.python-version` to match:

```bash
echo "3.X.Y" > .python-version
```

## 6. Create the venv

```bash
uv lock
uv venv --system-site-packages --python python3.X
source .venv/bin/activate
```

Verify it worked:

```bash
cat .venv/pyvenv.cfg | grep system-site
# should say: include-system-site-packages = true
```

## 7. Install dependencies

```bash
uv pip install -e .
```

> **Note:** do not run `uv sync` — it recreates the venv without `--system-site-packages`.

## 8. Setup Camera Model

The Pi's model is committed ready to use: `models/pi_imx500/mine_detector.rpk`
(`modelPath` in `config.json`). To deploy a new model, package the IMX export
from your training run (the export artifacts are not kept in the repo) and point
`modelPath` at the result:

```bash
imx500-package -i <export dir>/packerOut.zip -o <output dir>
```

## 9. Run vision code (from the vision directory)!

```bash
uv run tests/\[test\]RPICamera.py
```

## 10. Watch the live feed with detection boxes (headless)

`tests/mine_stream_test.py` runs the same `RPICamera` detection path and serves
the annotated camera feed over HTTP, so you can watch it from a browser on
another computer. Pi OS Lite needs OpenCV for the overlay drawing:

```bash
sudo apt install -y python3-opencv
```

Then, from the repo root with the venv active:

```bash
uv run vision/tests/mine_stream_test.py
```

It prints the URLs to open, e.g. `http://192.168.1.42:8000/`. Useful flags:

- `--port 8080` — change the HTTP port
- `--conf 0.4` — lower the confidence threshold to see more boxes
- `--config <path>` — use a different vision config JSON
- `--bitrate 2000000` — lower stream bitrate on a weak WiFi link
- `--bbox-order xy|yx` — override the `bboxOrder` config key (see below)

### Box coordinates

`capture_and_detect_mines()` returns `Detection.box` as `(cx, cy, w, h)` in
**pixels of the main camera stream**, with `Detection.imageSize` set to that
stream's size. The mapping from the network's square input tensor to the
preview frame is done by `IMX500.convert_inference_coords()`, which accounts for
the ISP scaler crop — normalized inference coords must never be scaled straight
onto the frame, or boxes come out stretched.

`bboxOrder` in the config says how the network orders the four numbers in each
raw box:

- `"xy"` — `[x1, y1, x2, y2]`. Ultralytics YOLO exported with `format="imx"`,
  which is what `models/pi_imx500` is. This is the default.
- `"yx"` — `[y1, x1, y2, x2]`. TensorFlow SSD models; picamera2's own default.

If this is wrong, detection still works but every box is **mirrored across the
image diagonal**: an object in the top-right gets a box in the bottom-left, and
box width and height are swapped. Objects near the diagonal look fine, which
makes it easy to miss. Flip `--bbox-order` if you see that.

## Multi-frame mine voting

`Vision.scan()` does not trust a single frame. It captures a burst of frames and
keeps a detection only if it appears in enough of them *and* its mean confidence
across those frames clears a bar. Association between frames is by bounding-box
IoU in image space.

The vote itself lives in `common/mine_voting.py`, deliberately kept free of
`dronekit`, `picamera2`, and `PIL` so it can be imported and tested anywhere.
`BIGVISIONCLASS.py` imports it for `Vision.scan()`.

Config keys (in `config.json` / `tests/mine_detection_config.json`):

| key | default | meaning |
| --- | --- | --- |
| `useVoting` | true | vote across a burst; `false` scans with a single frame |
| `scanFrames` | 10 | frames captured per scan |
| `minFrameHits` | 4 | frames a candidate must appear in to be confirmed |
| `minAverageConfidence` | 0.70 | mean score across those frames, inclusive |
| `voteIoU` | 0.45 | box overlap needed to call two frames' detections the same object |
| `voteThreshold` | 0.30 | per-frame cutoff for what enters the vote |

`voteThreshold` is deliberately looser than `confThreshold`. A detection
discarded at the camera can never pull a voted average *down*, so filtering the
burst at 0.65 would floor every average at 0.65 and make
`minAverageConfidence` a no-op. If `voteThreshold` is absent the camera falls
back to `confThreshold` and behaves exactly as it did before.

The confirmed `Detection.score` is the **burst average**, not any single frame's
score, and its box is taken from the highest-scoring frame.

### Turning the vote off

Set `"useVoting": false` to go back to single-shot scanning: `Vision.scan()`
captures one frame and keeps whatever clears `confThreshold`, and the other vote
keys (`scanFrames`, `minFrameHits`, `minAverageConfidence`, `voteIoU`,
`voteThreshold`) are ignored. The camera's per-frame gate follows the same
switch — it drops to `voteThreshold` only while voting is on, since with no
average to protect the loose gate would just let weak boxes through. Useful for
timing comparisons and for debugging whether the vote or the model is what is
dropping a mine; keep it on in flight.

### Cost

Inference runs on the IMX500 sensor, not the Pi, and is pipelined into the frame
stream — `capture_and_detect_mines()` waits for the next frame and reads an
output tensor the sensor already computed. An N-frame scan therefore costs N
camera frame intervals (~33 ms each at the default 30 fps inference rate), not N
model runs. A 10-frame scan (the configured default) is ~330 ms. Uploading the `.rpk` to the sensor is a
one-time startup cost, not a per-scan one.

Measure it on real hardware with:

```bash
uv run vision/tests/scan_timing_test.py
```

### Caveat: the frames are captured back to back

At ~33 ms apart the burst's frames are highly correlated. A false positive that is
*stable* — a rock, a shadow, a patch of dirt — will appear in every frame and pass
the hit count exactly as a real mine does; only `minAverageConfidence` rejects
it. Voting suppresses flicker, not persistent misclassification. If persistent
false positives turn out to be the problem, spacing the frames out (so drone
motion changes the viewpoint between them) is the lever, and it costs flight
time: at 10 frames, 200 ms spacing makes a scan ~2 s, 500 ms makes it ~5 s.

Fast drift is the opposite failure: if the drone moves enough that a mine's box
shifts by more than `voteIoU` allows between frames, each frame starts its own
track and nothing is ever confirmed. `vision/tests/mine_voting_test.py` covers
both edges.

## Interactive scan test (press Enter, see the result)

`tests/scan_trigger_test.py` runs one scan on demand and shows the verdict on a
live web feed. Trigger with **Enter in the terminal** or the **Scan button** on
the page; the result stays on screen until the next scan.

```bash
uv run vision/tests/scan_trigger_test.py
```

Open the printed URL, e.g. `http://192.168.1.42:8000/`.

Boxes are colored by how the vote judged each candidate:

| color | meaning |
| --- | --- |
| green | confirmed — passed both the frame count and the average confidence |
| amber | seen in enough frames, but the averaged confidence was too low |
| red | confident enough on average, but seen in too few frames |

The amber and red boxes are the point of the test. They are the near-misses, and
where they cluster tells you which threshold to move: a rock that keeps coming
up amber at 0.68 average means `minAverageConfidence` is sitting right on the
line. The side panel lists each candidate's per-frame scores, hit count, and
average, so you can see the whole vote rather than just its outcome.

Each scan writes a JSON record to `pathToDetections` with the full vote
breakdown and the thresholds in force, so false positives can be reviewed later.
Pass `--no-save` to skip that.

Threshold overrides, for tuning without editing the config:

- `--frames N` — frames per scan
- `--min-hits N` — frames required to confirm
- `--min-avg 0.75` — required average confidence
- `--vote-conf 0.2` — per-frame cutoff for entering the vote
- `--iou 0.35` — overlap needed to associate detections across frames
- `--port 8080`, `--bitrate 2000000`, `--bbox-order xy|yx` — as in `mine_stream_test.py`

This test does not connect to the drone, so there is no GPS projection — boxes
stay in image pixels.

## Testing off the Pi

Both of these run anywhere, no camera or model needed:

```bash
uv run vision/tests/mine_voting_test.py
```

covers the vote itself — hit counts, averaging, IoU association, and the drift
edges described above.

```bash
uv run vision/tests/scan_trigger_logic_test.py
```

covers `scan_trigger_test.py` against a scripted fake camera: the guard that
stops a held-down Enter key from starting overlapping scans, the JSON the page
polls, the saved scan record, and the overlay draw path. Timing is not covered
there — use `scan_timing_test.py` on the Pi for that.

## Trouble Shooting

If you're still getting issues running the code, try the following:

- Delete the .venv and walk back through steps 4-7
- Reboot the PI
