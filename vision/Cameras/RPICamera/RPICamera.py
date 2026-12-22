import time

import numpy as np

from picamera2 import Picamera2
from picamera2.devices import IMX500
from picamera2.devices.imx500 import NetworkIntrinsics

from vision.common.detection import Detection, merge_duplicates
from vision.common.image import Image
from vision.common.drone_coordinates import GimbalPose
from vision.Cameras.baseCamera import BaseCamera


class RPICamera(BaseCamera):
    piCam=None #Singleton Access
    def __init__(self, visionConfig):
        mount_rotation_deg = visionConfig.get("cameraMountRotationDeg", {})
        super().__init__(
            h_fov_deg=visionConfig.get("hFovDeg", 0.0),
            v_fov_deg=visionConfig.get("vFovDeg", 0.0),
            offset=tuple(visionConfig.get("cameraOffsetM", (0.0, 0.0, 0.0))),
            mount_rotation=GimbalPose(
                yaw=mount_rotation_deg.get("yaw", 0.0),
                pitch=mount_rotation_deg.get("pitch", 0.0),
                roll=mount_rotation_deg.get("roll", 0.0),
            ),
        )
        self.config = visionConfig
        RPICamera.piCam = self
        self.input_h = -1
        self.input_w = -1
        self.labels = []
        self.picam2 = None
        self.imx500 = None
        self.encoder = None  # set while start_video() is recording

        # Order of the four numbers in each raw box the network emits.
        #   "xy" -> [x1, y1, x2, y2]   (Ultralytics YOLO exported with format="imx")
        #   "yx" -> [y1, x1, y2, x2]   (TensorFlow SSD models, picamera2's default)
        # Getting this wrong mirrors every box across the image diagonal, so boxes
        # land in the transposed spot and come out with width/height swapped.
        self.bbox_order = self.config.get("bboxOrder", "xy")

        # Per-frame cutoff for what leaves this camera. Multi-frame voting needs a
        # looser gate than the old single-shot one: a detection dropped here can
        # never pull the voted average down, so filtering at confThreshold would
        # floor every average at confThreshold and make the vote's own confidence
        # gate a no-op. "voteThreshold" is that looser gate; without it set, the
        # camera behaves exactly as it did before.
        # With voting turned off ("useVoting": false) there is no average to
        # protect, so the strict single-shot gate is the right one.
        if self.config.get("useVoting", True):
            self.detect_threshold = self.config.get("voteThreshold", self.config["confThreshold"])
        else:
            self.detect_threshold = self.config["confThreshold"]

    def initialize_camera(self) -> None:
        self.imx500 = IMX500(self.config["modelPath"])
        self.input_w, self.input_h = self.imx500.get_input_size()

        intrinsics = self.imx500.network_intrinsics or NetworkIntrinsics()
        intrinsics.task = "object detection"
        intrinsics.update_with_defaults()

        self.picam2 = Picamera2(self.imx500.camera_num)

        """
      self.picam2: Picamera2 = Picamera2()
      self.camera_config = self.picam2.create_preview_configuration(
      main = {"size": self.config["mainRes"]},
      lores = {"size": self.config["loresRes"], "format": "YUV420"}
      )
      """
        # Optional second, smaller stream for start_video(). Only configured when
        # "videoRes" is set, so the camera is unchanged otherwise.
        video_res = self.config.get("videoRes")
        lores = {"size": tuple(video_res), "format": "YUV420"} if video_res else None
        # Our .rpk files carry no inference rate, so without "frameRate" the camera
        # runs at 30 fps and the chip only analyses some frames (robust2: 1 in 4,
        # ~7/s). At 15 fps robust2 analyses every frame.
        frame_rate = self.config.get("frameRate") or intrinsics.inference_rate
        config = self.picam2.create_preview_configuration(
            lores=lores, controls={"FrameRate": frame_rate}, buffer_count=12
        )

        self.picam2.configure(config)
        self.picam2.set_controls({"ExposureTime": self.config["shutterSpeed"]})  # in microseconds
        self.picam2.start_preview(False)
        self.imx500.show_network_fw_progress_bar()
        self.picam2.start()

        with open(self.config["labelsPath"]) as f:
            self.labels = [line.strip() for line in f if line.strip()]

    def capture_and_detect_mines(self) -> list[Detection]:
        if self.input_w == -1 or self.input_h == -1:
            print("Camera not initialized, call initialize_camera()")
            return []
        # Frames the chip did not analyse carry no outputs. Skip them, so every call
        # is one analysed frame: otherwise a 10-frame scan can hold only 2-3 real
        # analyses and never reach minFrameHits. Also covers the model upload
        # right after start (up to ~1 min on the first run after boot).
        deadline = time.monotonic() + self.config.get("outputTimeoutS", 2.0)
        while True:
            metadata = self.capture_image(only_metadata=True).metadata
            outputs = self.imx500.get_outputs(metadata, add_batch=True)
            if outputs is not None:
                break
            if time.monotonic() > deadline:
                print("WARNING: model returned no outputs.")
                return []
        if len(outputs) < 3:
            print(
                f"WARNING: model returned {len(outputs)} output tensors, "
                f"expected >=3 (boxes, scores, classes). "
                f"Output format may not match this parser."
            )
            return []

        boxes = np.asarray(outputs[0][0], dtype=float)
        scores = np.asarray(outputs[1][0], dtype=float)
        classes = np.asarray(outputs[2][0])

        if boxes.size == 0:
            return []

        # Normalize the corner order to [y1, x1, y2, x2], which is what
        # convert_inference_coords() takes.
        if self.bbox_order == "xy":
            boxes = boxes[:, [1, 0, 3, 2]]

        # convert_inference_coords() wants 0..1 coordinates. Some exports emit
        # input-tensor pixels instead, so scale those down first.
        if np.nanmax(np.abs(boxes)) > 1.5:
            boxes = boxes / np.array(
                [self.input_h, self.input_w, self.input_h, self.input_w], dtype=float
            )

        frame_w, frame_h = self.picam2.camera_configuration()["main"]["size"]

        dets = []
        for box, score, cls in zip(boxes, scores, classes):
            if score < self.detect_threshold:
                continue
            cls = int(cls)
            name = self.labels[cls] if 0 <= cls < len(self.labels) else f"id_{cls}"

            # The network sees a square crop of the sensor, not the full preview
            # frame, so normalized inference coords cannot be scaled straight
            # onto the frame. convert_inference_coords() applies the ISP scaler
            # crop and returns (x, y, w, h) in main-stream pixels.
            x, y, w, h = self.imx500.convert_inference_coords(tuple(box), metadata, self.picam2)
            dets.append(
                Detection(
                    float(score),
                    (x + w / 2, y + h / 2, w, h),  # (cx, cy, w, h), main-frame pixels
                    (frame_w, frame_h),
                )
            )

        # Before maxDetections, so duplicates of one mine can't fill every slot.
        dets = merge_duplicates(dets, self.config.get("mergeRadius", 0.0))
        dets.sort(key=lambda d: d.score, reverse=True)
        dets = dets[: self.config["maxDetections"]]

        return dets

    def start_video(self, path: str, bitrate: int = 4_000_000) -> None:
        """Record every frame to `path` (raw H.264) with the hardware encoder, plus
        `<path>_pts.txt` with one timestamp per frame, while detection keeps running.
        Needs "videoRes" (e.g. [1280, 960]) in the config. On a Pi Zero 2 W, 1280x960
        did not slow the model (15 analyses/s with and without video)."""
        if self.picam2 is None or not self.config.get("videoRes"):
            print('Video needs an initialized camera and "videoRes" in the config')
            return
        from picamera2.encoders import H264Encoder
        from picamera2.outputs import FileOutput

        self.encoder = H264Encoder(bitrate=bitrate)
        self.picam2.start_encoder(
            self.encoder, FileOutput(path, pts=f"{path}_pts.txt"), name="lores"
        )

    def stop_video(self) -> None:
        if self.encoder is not None:
            self.picam2.stop_encoder()
            self.encoder = None

    def capture_image(self, only_metadata: bool) -> Image:
        # capture image and return as vision.common.image.Image object
        # also return metadata for detection parsing
        if self.input_w == -1 or self.input_h == -1 or self.picam2 is None:
            print("Camera not initialized, call initialize_camera()")
            return None
        if only_metadata:
            return Image(None, self.picam2.capture_metadata())

        request = self.picam2.capture_request()
        im = request.make_image("main")
        metadata = request.get_metadata()
        request.release()
        return Image(im, metadata)
