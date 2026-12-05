# Bench tests on the Pi with robust2

Raw frames and logs of these tests are kept off-repo (JPEGs are excluded by `vision/.gitignore`).
`stills_endurance_test.py` is the script of the 2026-12-03 stills/endurance test.

## 2026-11-30

Live `vision/tools/mine_live.py` on the Pi Zero 2 W + AI Camera, int8 robust2, threshold 0.4, merge 1.0, grid 1.
Frames grabbed from the MJPEG stream (640x480, boxes drawn), 10 frames over 30 s; detections from the Pi log.

| Folder | Scene | Result |
|---|---|---|
| `2026-11-30_close_to_far` | camera still, pointing at the ceiling; olive mine held in the hand, walking away | mine **not** detected; a small dark dot on a ceiling tile detected at 0.73-0.82 the whole time |
| `2026-11-30_floor_low_to_high` | mint-green mine on grey carpet, camera pointing down, raised from ~0.5 m to arm height | detected in every frame where it is in view (0.50-0.88), one box per mine, also when motion-blurred |

Notes: the indoor ceiling/hand scene is far from training (top-down, ground). The olive mine and 15-20 ft heights
are still untested. The Pi rebooted once while loading the model (power suspected) and once lost the camera until
the ribbon cable was reseated.

## 2026-12-03 (Pi at 10.106.92.13, same Pi)

| Folder | Test | Result |
|---|---|---|
| `2026-12-03_olive_floor` | two mines on grey carpet, camera pointing down, ~0.5 m to arm height | light-green mine detected in every frame it is in (0.73-0.88), one box; the second mine (yellow-green in the video, probably the olive one, to confirm) **never** detected; no false alarms |
| `2026-12-03_stills_endurance` | model + JPEG stills from the same stream (`stills_endurance_test.py`) | see below |

Camera clock: `SensorTimestamp` is `CLOCK_MONOTONIC` (time since boot); frames reach the script ~45 ms
(42-46) after it; frame interval exactly 66.7 ms at 15 fps. Pi wall clock NTP-synced (< 0.1 s from the laptop).

Stills while the model runs (indoors, no case, camera lying on a table so the scene was almost blank):

| Phase | Inference/s | Still time (median / max) | JPEG size | Min free RAM | Max temp |
|---|---|---|---|---|---|
| no stills, 2028x1520 stream | 15.0 | - | - | 91 MB | 42 °C |
| still every 2 s, 2028x1520 | 14.4 | 0.20 / 0.30 s | ~200 KB | 96 MB | 44 °C |
| still every 2 s, 4056x3040 (sensor full mode) | **2.7** | 0.63 / 0.76 s | ~1.3 MB | 60 MB | 45 °C |
| 12 min endurance, 2028x1520 every 2 s | 14.4 | 0.20 / 0.25 s | ~175 KB | 100 MB | 44.5 °C |

No throttling (`0x0`) at any point. Full resolution kills inference (sensor full mode is slow and the Zero
struggles), so the flight-day script should save stills from the 2028x1520 stream. Caveat: the scene was nearly
blank, so JPEGs of textured grass will be several times larger and slower to encode, and outdoor sun/a closed
case will run hotter: repeat outdoors before the flight.
