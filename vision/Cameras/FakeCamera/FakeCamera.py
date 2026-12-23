import time

import numpy as np

from vision.Cameras.baseCamera import BaseCamera
from vision.common.detection import Detection
from vision.common.image import Image


class FakeCamera(BaseCamera):
    """Laptop stand-in for RPICamera: no hardware, real frame timing, random mines.

    Each frame has a `mineChance` chance of one mine, reported as 1-3 slightly
    shifted boxes like the int8 IMX500 model does, so duplicate merging and the
    multi-frame vote can be exercised off the Pi. Seeded, so runs repeat.

    Config keys (all optional): fps (15), imageSize ([4056, 3040], full sensor),
    mineChance (0.1), seed (0), plus the FOV / mount keys RPICamera uses.
    """

    def __init__(self, visionConfig: dict | None = None):
        config = visionConfig or {}
        super().__init__(
            h_fov_deg=config.get("hFovDeg", 0.0),
            v_fov_deg=config.get("vFovDeg", 0.0),
            offset=tuple(config.get("cameraOffsetM", (0.0, 0.0, 0.0))),
        )
        self.config = config
        self.fps = config.get("fps", 15)
        self.image_size = tuple(config.get("imageSize", (4056, 3040)))
        self.mine_chance = config.get("mineChance", 0.1)
        self.rng = np.random.default_rng(config.get("seed", 0))
        self.next_t = None

    def initialize_camera(self) -> None:
        self.next_t = time.monotonic()

    def _wait_for_frame(self) -> None:
        if self.next_t is None:
            self.initialize_camera()
        self.next_t += 1 / self.fps
        time.sleep(max(0.0, self.next_t - time.monotonic()))

    def capture_and_detect_mines(self) -> list[Detection]:
        self._wait_for_frame()
        if self.rng.random() >= self.mine_chance:
            return []
        w, h = self.image_size
        cx, cy = self.rng.uniform(40, w - 40), self.rng.uniform(40, h - 40)
        return [
            Detection(
                float(self.rng.uniform(0.4, 0.9)),
                (cx + self.rng.normal(0, 2), cy + self.rng.normal(0, 2), 30.0, 22.0),
                self.image_size,
            )
            for _ in range(self.rng.integers(1, 4))
        ]

    def capture_image(self, only_metadata: bool) -> Image:
        self._wait_for_frame()
        metadata = {
            "SensorTimestamp": time.monotonic_ns(),
            "ExposureTime": 1000,
            "AnalogueGain": 1.0,
        }
        if only_metadata:
            return Image(None, metadata)
        w, h = self.image_size
        return Image(self.rng.integers(0, 255, (h, w, 3), dtype=np.uint8), metadata)
