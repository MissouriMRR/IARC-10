"""Pathed-mission sim test: runs run.py in MRRSim against pathed_mission_config.json.

    MRRSimulator.exe run --vehicles 1 --design IARC --project . \
        --home 34.6251269,-86.8091462,15,0 tests/pathed_mission_sim.py

The camera is MrrsimCamera, so the design's camera must stream pictures to the
script (Vehicles tab). With --script-args="--stub-camera", MrrsimCamera is
replaced by a stub that returns a blank frame per capture, for designs without
a streaming camera. Other script args are passed on to run.py.

Then, from the host, send the app's ARM (520) and, once armed, START_MISSION (540)
to 127.0.0.1:5001.
"""

import os
import runpy
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)
os.chdir(REPO)

args = sys.argv[1:]
if "--stub-camera" in args:
    args.remove("--stub-camera")

    from PIL import Image as PILImage

    from vision.Cameras.MrrsimCamera.MrrsimCamera import MrrsimCamera
    from vision.common.image import Image

    _captures = 0

    def _initialize_camera(self) -> None:
        self.receiver = object()

    def _capture_image(self, only_metadata: bool) -> Image:
        global _captures
        _captures += 1
        print(f"[stub camera] capture {_captures}", flush=True)
        return Image(PILImage.new("RGB", (640, 480)), None)

    MrrsimCamera.initialize_camera = _initialize_camera
    MrrsimCamera.capture_image = _capture_image

if "-a" not in args and "--airsim" not in args:
    args.append("-a")
if "--config" not in args:
    args += ["--config", "tests/pathed_mission_config.json"]

sys.argv = ["run.py", *args]
runpy.run_path("run.py", run_name="__main__")
