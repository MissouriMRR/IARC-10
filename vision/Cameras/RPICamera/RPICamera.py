import numpy as np

try:
    from dt_apriltags import Detector
except ImportError:  # mine detection works without the apriltag library
    Detector = None
from picamera2 import Picamera2
from picamera2.devices import IMX500
from picamera2.devices.imx500 import NetworkIntrinsics

from vision.common.detection import Detection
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
        config = self.picam2.create_preview_configuration(
            controls={"FrameRate": intrinsics.inference_rate}, buffer_count=12
        )

        self.picam2.configure(config)
        self.picam2.set_controls({"ExposureTime": self.config["shutterSpeed"]})  # in microseconds
        self.picam2.start_preview(False)
        self.imx500.show_network_fw_progress_bar()
        self.picam2.start()

        with open(self.config["labelsPath"]) as f:
            self.labels = [line.strip() for line in f if line.strip()]

        # Detect tags
        if Detector is None:
            print("WARNING: dt_apriltags not installed, apriltag detection disabled.")
            self.apriltagDetector = None
        else:
            self.apriltagDetector = Detector(
                families="tag36h11", nthreads=4, quad_decimate=2.0, refine_edges=1, debug=0
            )

    def capture_and_detect_mines(self) -> list[Detection]:
        if self.input_w == -1 or self.input_h == -1:
            print("Camera not initialized, call initialize_camera()")
            return []
        metadata = self.capture_image(only_metadata=True).metadata
        outputs = self.imx500.get_outputs(metadata, add_batch=True)
        if outputs is None:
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

        dets.sort(key=lambda d: d.score, reverse=True)
        dets = dets[: self.config["maxDetections"]]

        return dets

    def capture_and_detect_apriltags(self) -> list[Detection]:
        if self.input_w == -1 or self.input_h == -1:
            print("Camera not initialized, call initialize_camera(")
            return []
        if self.apriltagDetector is None:
            print("dt_apriltags not installed, cannot detect apriltags")
            return []
        PILImage = self.capture_image(only_metadata=False)
        grayscale_Image = PILImage.image.convert("L")  # convert to grayscale for apriltag
        gray_array = np.array(grayscale_Image, dtype=np.uint8)
        apriltags = self.apriltagDetector.detect(gray_array)

        frame_size = self.picam2.camera_configuration()["main"]["size"]
        detections = []
        for i in apriltags:
            width = i.corners[2][0] - i.corners[0][0]
            height = i.corners[2][1] - i.corners[0][1]
            # corners are already in main-frame pixels, same space as mine boxes
            detections.append(Detection(1.0, (i.center[0], i.center[1], width, height), frame_size))
        return detections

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
