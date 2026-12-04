# Flight day: capture with the AI Camera

Script: `vision/tools/flight_capture.py` (imports `make_tiles`, `parse_detections`, `merge_duplicates`
from `mine_live.py`, so both files go together). Model: **robust2**. All commands run in
PowerShell on the laptop.

## Two modes (`--mode` is required)

| | `--mode dataset` | `--mode blackbox` |
|---|---|---|
| Goal | training photos (the main goal of the day) | judge the model live, open in the black-box replay |
| Photos | 2028x1520, every 1 s + 1/s on detections | 2028x1520, only on detections (max 1/s) |
| Exposure | auto, favouring short times (less blur) | auto |
| Video | off | 1280x960, every frame |
| Detection, `frames.jsonl`, telemetry, altitude | yes | yes |

Any of these can be changed on the command line (`--video off`, `--interval 0.5` ...).

Photos are taken from the running 2028x1520 stream (no mode switch). Measured on the Pi
(2026-12-03, `vision/training/pi_tests/README.md`): ~0.2 s per photo and the model keeps 14.4 analyses/s at
15 fps; 4056x3040 drops the model to 2.7/s, so do not use `--photo-size 4056x3040` in flight.

`flight_capture.py` bench test on the Pi (2026-12-03, 30 s each, indoors, camera on a table):

| | `dataset` | `blackbox` |
|---|---|---|
| Analyses/s | 15.0 | 15.0 (video does not slow the model) |
| Photos | 29 in 30 s, 0 skipped, ~350 KB each | none (no mine in view, as expected) |
| Frames lost | 1 gap of 2 frames in 442 | 0 in 445 |
| Video | - | 444 frames, 2.5 MB / 30 s (~0.3 GB/h on a still scene) |
| Temp / throttled | 41 °C / 0x0 | 43 °C / 0x0 |

- With a light-green mine on carpet, camera pointing down (20 s each mode): detected in every analysed
  frame (blackbox 282/282, dataset 278/278), one box, conf 0.73-0.88, no false alarms; still 15 analyses/s,
  0 skipped photos, ~1 MB per photo (textured carpet). The box from `detections.jsonl` (`box_px / 2`) drawn
  on the matching photo sits exactly on the mine (`flight-day/bench/check_boxes.jpg`).
- Same scene with a second, pale grey-green mine added (`dataset`, 20 s): **both mines detected in all
  271 frames**, one box each; pale mine conf 0.82-0.88, bright-green mine 0.50-0.73 (lower than alone).
  In the 2026-11-30/12-03 `mine_live.py` tests the second mine was never detected; here it is at a
  different spot/angle. Still to check: which one is really the olive mine, and outdoors.
- Start-up: ~20 s from the command to the first recorded frame (Python, camera, model upload).
  If the phone starts the run, start it before reaching the area.
- `timing_ms.sensor_to_script` came out ~105-110 ms (not ~45 ms): the script reads each frame about one
  frame period after it arrives. Timestamps are not affected (they use the sensor time).
- Exposure indoors was ~20 ms even with short exposure: outdoors in sun it will be much shorter.
- Video vs `frames.jsonl`: 444 video frames for 445 lines, so one end is off by one frame; `video_pts.txt`
  starts at 0. Matching video frames to `frame` numbers still has to be checked (black-box side).
The folder name includes the mode: `~/flights/YYYY-MM-DD_HHMMSS_<mode>[_<name>]/`.

Plan for the day: first flights in `dataset` (guarantees the photos), then `blackbox` flights,
alternating with and without `--grid 2`.

## Before leaving (Pi on the desk, with Wi-Fi)

```powershell
ssh mrr-pi hostname
```
Copy the model and the scripts to the Pi first if not done yet (see `vision/tools/README.md`; run from
the repository root, creates `~/mine-test-robust2`):
```powershell
ssh mrr-pi "mkdir -p ~/mine-test-robust2"
scp vision\models\pi_imx500\mine_detector_robust2.rpk mrr-pi:mine-test-robust2/network.rpk
scp vision\models\pi_imx500\labels.txt vision\tools\flight_capture.py vision\tools\mine_live.py mrr-pi:mine-test-robust2/
```

30 s bench test of each mode, then check the files (watch `busy-skip`, `an/s`, temperature, `THROTTLED`):
```powershell
ssh mrr-pi "cd ~/mine-test-robust2 && python3 flight_capture.py --mode dataset --duration 30 --name bench"
```
```powershell
ssh mrr-pi "cd ~/mine-test-robust2 && python3 flight_capture.py --mode blackbox --duration 30 --name bench"
```
```powershell
ssh mrr-pi "ls -la ~/flights/*/ | tail -20; df -h ~"
```
- `dataset`: expect ~14 `an/s` and `busy-skip` near 0 (as measured). Do it outdoors on grass:
  textured JPEGs are bigger and slower than the indoor test.
- `blackbox`: if `an/s` is clearly lower than in `dataset`, the video is too heavy: add `--video off`
  (or a smaller `--video 640x480`).

## In the field

Start (keeps running if SSH drops). Dataset flight:
```powershell
ssh mrr-pi "cd ~/mine-test-robust2 && nohup python3 flight_capture.py --mode dataset --nominal-alt-ft 15 --name zone1_15ft > ~/flight_capture.log 2>&1 &"
```
Black-box flight (run once with `--grid 2` and once without):
```powershell
ssh mrr-pi "cd ~/mine-test-robust2 && nohup python3 flight_capture.py --mode blackbox --grid 2 --nominal-alt-ft 15 --name zone1_15ft_grid2 > ~/flight_capture.log 2>&1 &"
```
Set `--nominal-alt-ft` to the planned height of that flight (15 or 20) and `--name` to something
you will recognise later.
Watch the status line (once per second: photos, detections, free MB, telemetry, altitude, CPU temp):
```powershell
ssh mrr-pi "tail -f ~/flight_capture.log"
```
Stop (clean: closes the JSONL, writes camera.json):
```powershell
ssh mrr-pi "pkill -TERM -f flight_capture.py; sleep 2; tail -3 ~/flight_capture.log"
```
One run = one folder. Do a run per flight.

Useful options: `--interval 0.5` (timed photo every N s), `--det-photo-rate 2` (extra photos on
detections, max per s), `--min-free-mb 500`, `--exposure-us 1000` (fixed short exposure if photos
are still blurred), `--notes "..."`, `--mavlink udpin:127.0.0.1:14552` (telemetry, still to be
decided with the team; if it fails the run goes on without telemetry).

## Bring the data back

```powershell
scp -r mrr-pi:flights .\flight-day\
```
Each run folder is also a black-box session: copy it to `data\sessions\` of the blackbox repo to open it in
the replay (`python validate_session.py <folder>` checks it).

## Files per run (`~/flights/YYYY-MM-DD_HHMMSS_<mode>_<name>/`)

| File | What |
|---|---|
| `YYYYMMDD_<n>_<idx>.jpg` | Photos, full field of view, 2028x1520 (half of the sensor) |
| `frames.jsonl` | Black box: one line per frame (with or without detections), `timing_ms`, Pi temp/throttle/CPU, `photo` when one was taken. `"analysed": false` = ROI settle frame, no inference |
| `detections.jsonl` | Per mine (for the coordinates team): like `mine_live.py --log` + photo, altitude, lat/lon, attitude |
| `photos.jsonl` | Per photo: time, sensor timestamp, exposure, reason (timed/detection), telemetry snapshot |
| `camera.json`, `geo.txt` | Team format; null / not listed when there is no telemetry |
| `telemetry.jsonl` | Black box: `t_unix, lat, lon, alt_m, roll, pitch, yaw` (only with `--mavlink`) |
| `mavlink.jsonl` | Raw MAVLink messages (only with `--mavlink`) |
| `video.h264`, `video_pts.txt` | Only with `--video`: every frame + its timestamp (convert to mp4 on the laptop) |
| `session.json` | Black-box metadata (version, model, threshold, grid, ...) + all settings |

Altitude (`altitude_m` + `altitude_source` in every detection and photo; `altitude` in
`camera.json`): the measured height is always preferred. Order: `lidar` (MAVLink DISTANCE_SENSOR
id 2, the team's rangefinder3, if valid and < 2 s old) > `baro` (flight controller relative
altitude) > `nominal` (`--nominal-alt-ft`).

`center_px`, `box_px`, `roi`, `image_size` are in full-sensor pixels (4056x3040). In a 2028x1520
photo the same point is at `center_px / 2`.

Times: `t_unix` / `time_unix` = moment the frame was exposed, from the camera's `SensorTimestamp`
(CLOCK_MONOTONIC) + the offset saved in `session.json` (`clock.mono_to_unix_ns`). The frame reaches
the script ~45 ms later (`timing_ms.sensor_to_script`).

Space: ~1 MB per photo on textured carpet (grass may be a bit more). `dataset` 1-2 photos/s, so
~60-120 MB per minute; `blackbox` up to ~1.8 GB/h of video + ~1 photo/s while a mine is in view.
20 GB free on the Pi card is several hours.

## Notes

- The Pi has no clock battery: its wall clock comes from NTP and can be wrong without internet.
  Check `ssh mrr-pi date` before flying. With telemetry, `clock_offset_s` (GPS time - Pi time,
  from MAVLink `SYSTEM_TIME`) is saved in every photo.
- Not measured yet: whether the chip's detections belong to the same frame or the previous one.
- Without telemetry, match photos to the flight controller log afterwards by `t_unix`.
- Bench tests (`vision/training/pi_tests/README.md`): the Pi rebooted once while loading the model (power suspected) and
  once lost the camera until the ribbon was reseated. Use a solid 5 V supply on the drone and watch
  for `THROTTLED` in the status line (under-voltage shows there).
