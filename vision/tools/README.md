# Pi tools for the mine detector (AI Camera)

Standalone scripts that run on the Raspberry Pi with the AI Camera (IMX500). They are for bench tests and the
flight day; the flight code uses `vision/Cameras/RPICamera` instead. They need only what the Pi setup in
`vision/README.md` installs (`python3-picamera2`, `imx500-all`) and run with the system `python3`.

| Script | Use it to |
|---|---|
| `mine_live.py` | Watch detections live in a browser (`--stream`), log every detection (`--log`), try the 2x2 ROI scan (`--grid 2`) |
| `roi_snapshot.py` | Take one photo with the detections of the whole image (green) and of the 2x2 scan (blue) drawn on it |
| `flight_capture.py` | Record a flight: photos for the dataset, detections, frame timing, Pi temperature, telemetry. Guide: [FLIGHT_DAY.md](FLIGHT_DAY.md) |
| `camera_calibration_datasheet.yaml` | Provisional camera intrinsics from the datasheet (not calibrated yet) |

`flight_capture.py` and `roi_snapshot.py` import from `mine_live.py`: keep the three in the same folder.

## Coordinates

`center_px`, `box_px` (`[x, y, w, h]`, top-left corner) and `image_size` are **always in full-sensor pixels
(4056x3040)**, whatever the ROI or the video size. With an ROI, Picamera2's `convert_inference_coords` is off by up
to ~1000 px (it ignores the ROI), so these scripts convert themselves: `sensor = roi_x + relative * roi_w`.
An ROI change takes effect one frame later, and `ScalerCrop` is in pixel-array coordinates (active area offset
`PixelArrayActiveAreas[0]`, (8, 16) on this sensor).

## Copy the model and scripts to the Pi

From the repository root, in PowerShell on the laptop (`pi` = your SSH host for the Pi):

```powershell
ssh pi "mkdir -p ~/mine-test"
scp vision\models\pi_imx500\mine_detector_robust2.rpk pi:mine-test/network.rpk
scp vision\models\pi_imx500\labels.txt vision\tools\mine_live.py vision\tools\roi_snapshot.py vision\tools\flight_capture.py pi:mine-test/
```

The first start uploads the network to the camera (about 1 minute); later starts in the same boot are faster.

## Live view

```powershell
ssh pi "cd ~/mine-test && python3 mine_live.py --stream"
```

Open `http://<pi-ip>:8000` in a browser (lowest delay). In VLC: `vlc --network-caching=0 --demux=mjpeg http://<pi-ip>:8000/stream.mjpg`.
Ctrl-C stops it. Useful options:

| Option | Default | |
|---|---|---|
| `--threshold` | 0.4 | Keep it: 0.3-0.5 give the same results in int8, 0.6 misses mines |
| `--merge` | 1.0 | Merge boxes whose centers are closer than 1x box size. The int8 model needs it; `0` turns it off |
| `--grid` | 1 | `2` = 2x2 ROI scan: mines 2x bigger, each tile analysed ~4 times/s instead of 15 |
| `--log FILE` | off | One JSON line per detection: `time_unix`, `sensor_timestamp_ns`, `label`, `conf`, `center_px`, `box_px`, `image_size`, `roi` |
| `--size` | 640x480 | Video size of the stream only |

## Snapshot (whole image vs 2x2 scan)

```powershell
ssh pi "cd ~/mine-test && python3 roi_snapshot.py --out /tmp/snapshot.jpg"
scp pi:/tmp/snapshot.jpg .
```

## Measured on the Pi Zero 2 W (details: `vision/training/pi_tests/README.md`)

- 15 analyses/s on the whole sensor; 43-45 °C indoors, no throttling over 12 minutes.
- Taking a 2028x1520 JPEG from the running stream costs ~0.2 s and the model keeps ~14.4 analyses/s.
  At 4056x3040 the sensor's full mode drops the model to 2.7 analyses/s: do not use it while detecting.
- `SensorTimestamp` is `CLOCK_MONOTONIC` (time since boot). Frames reach the script ~45 ms after it.
- Power: the Pi rebooted once while uploading the network, and once lost the camera until the ribbon cable was
  reseated. Use a good 5 V / 2.5 A supply and check the cable if `rpicam-hello --list-cameras` shows no camera.

## Test checklist

1. Mine on the ground, camera pointing straight down, from ~0.5 m up to arm height: one box per mine?
2. Same scene without a mine for 30 s: count false alarms.
3. `--grid 2` vs whole image at the highest point you can reach.
4. Bright green things (LEDs, leaves) and small dark dots on plain surfaces: older models fired on them.
