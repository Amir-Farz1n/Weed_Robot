"""Reusable OAK-D Lite RGB-depth capture and YOLO weed detector.

This module has no ROS dependency, so it can be imported by an rclpy node.
Its main public methods are:

    camera_setup() -> None
    capture_image() -> OAKCapture
    detect_weed(capture) -> tuple[int, float, float, float] | None
    get_class_name(class_id) -> str

The returned tuple is ``(class_id, X, Y, Z)``. Coordinates are in millimetres
in the RGB camera frame: ``+X`` points right, ``+Y`` points down, and ``+Z``
points forward.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timedelta
from pathlib import Path
from threading import Lock

import cv2
import depthai as dai
import numpy as np
from ultralytics import YOLO


DetectionResult = tuple[int, float, float, float]


@dataclass(frozen=True, slots=True)
class OAKCapture:
    """One synchronized RGB-depth capture.

    Attributes:
        image: Portrait or full-size BGR image used for YOLO.
        depth_mm: Depth map aligned with ``image``, in millimetres.
        camera_matrix: Intrinsic matrix for the full RGB frame.
        crop_offset: ``(x, y)`` offset of ``image`` inside the full RGB frame.
    """

    image: np.ndarray
    depth_mm: np.ndarray
    camera_matrix: np.ndarray
    crop_offset: tuple[int, int]


class OAKWeedDetector:
    """Capture synchronized OAK RGB-depth data and locate a weed in 3D."""

    def __init__(
        self,
        model_path: str | Path | None = None,
        *,
        confidence_threshold: float = 0.70,
        inference_size: int = 640,
        rgb_width: int = 1280,
        rgb_height: int = 720,
        fps: float = 2.0,
        warmup_frames: int = 20,
        use_portrait_crop: bool = True,
        target_class_name: str | None = None,
        min_depth_mm: int = 200,
        max_depth_mm: int = 5000,
        depth_roi_fraction: float = 0.10,
    ) -> None:
        """Configure the detector without opening the camera yet.

        Args:
            model_path: Path to ``best.pt``. A relative path is resolved beside
                this module. If omitted, ``best.pt`` beside this module is used.
            confidence_threshold: Minimum YOLO confidence accepted.
            inference_size: YOLO inference image size.
            rgb_width: Requested RGB width before portrait cropping.
            rgb_height: Requested RGB height before portrait cropping.
            fps: RGB and stereo frame rate.
            warmup_frames: Synchronized frames discarded during first startup.
            use_portrait_crop: Return a centered 9:16 RGB-depth crop. The
                default 1280x960 capture becomes 540x960.
            target_class_name: Optional class filter such as ``"Dandelion"``.
                If omitted, all model classes are eligible.
            min_depth_mm: Smallest valid depth measurement.
            max_depth_mm: Largest valid depth measurement.
            depth_roi_fraction: Half-width and half-height of the center depth
                region as a fraction of the detected bounding-box dimensions.
        """
        if not 0.0 < confidence_threshold <= 1.0:
            raise ValueError("confidence_threshold must be between 0 and 1")
        if inference_size <= 0:
            raise ValueError("inference_size must be positive")
        if rgb_width <= 0 or rgb_height <= 0:
            raise ValueError("RGB dimensions must be positive")
        if fps <= 0:
            raise ValueError("fps must be positive")
        if warmup_frames < 0:
            raise ValueError("warmup_frames cannot be negative")
        if min_depth_mm <= 0 or max_depth_mm <= min_depth_mm:
            raise ValueError("Depth limits are invalid")
        if not 0.0 < depth_roi_fraction <= 0.5:
            raise ValueError("depth_roi_fraction must be between 0 and 0.5")

        module_directory = Path(__file__).resolve().parent

        if model_path is None:
            resolved_model_path = module_directory / "best.pt"
        else:
            resolved_model_path = Path(model_path).expanduser()
            if not resolved_model_path.is_absolute():
                resolved_model_path = module_directory / resolved_model_path

        resolved_model_path = resolved_model_path.resolve()

        if not resolved_model_path.is_file():
            raise FileNotFoundError(
                f"YOLO model was not found: {resolved_model_path}"
            )

        self.model_path = resolved_model_path
        self.confidence_threshold = float(confidence_threshold)
        self.inference_size = int(inference_size)
        self.rgb_width = int(rgb_width)
        self.rgb_height = int(rgb_height)
        self.fps = float(fps)
        self.warmup_frames = int(warmup_frames)
        self.use_portrait_crop = bool(use_portrait_crop)
        self.target_class_name = target_class_name
        self.min_depth_mm = int(min_depth_mm)
        self.max_depth_mm = int(max_depth_mm)
        self.depth_roi_fraction = float(depth_roi_fraction)

        self.model = YOLO(str(self.model_path))

        # Save inference images beside the model. With the ROS configuration
        # shown by the caller, this resolves to /home/pi/code_lab/pic.
        self.picture_directory = self.model_path.parent / "pic"
        self.picture_directory.mkdir(parents=True, exist_ok=True)

        self._camera_lock = Lock()
        self._model_lock = Lock()
        self._save_lock = Lock()
        self._pipeline: dai.Pipeline | None = None
        self._output_queue = None
        self._camera_matrix: np.ndarray | None = None
        self._started = False

    @staticmethod
    def _center_crop_bounds(
        image_width: int,
        image_height: int,
        aspect_width: int,
        aspect_height: int,
    ) -> tuple[int, int, int, int]:
        """Return ``x1, y1, x2, y2`` for a centered aspect-ratio crop."""
        target_ratio = aspect_width / aspect_height
        current_ratio = image_width / image_height

        if current_ratio > target_ratio:
            crop_width = int(round(image_height * target_ratio))
            x1 = (image_width - crop_width) // 2
            return x1, 0, x1 + crop_width, image_height

        crop_height = int(round(image_width / target_ratio))
        y1 = (image_height - crop_height) // 2
        return 0, y1, image_width, y1 + crop_height

    def _create_pipeline(
        self,
    ) -> tuple[dai.Pipeline, object, np.ndarray]:
        """Build the RGB, aligned-stereo-depth, and synchronization pipeline."""
        pipeline = dai.Pipeline()

        rgb_socket = dai.CameraBoardSocket.CAM_A
        left_socket = dai.CameraBoardSocket.CAM_B
        right_socket = dai.CameraBoardSocket.CAM_C

        rgb_camera = pipeline.create(dai.node.Camera).build(rgb_socket)
        left_camera = pipeline.create(dai.node.Camera).build(left_socket)
        right_camera = pipeline.create(dai.node.Camera).build(right_socket)

        stereo = pipeline.create(dai.node.StereoDepth)
        sync = pipeline.create(dai.node.Sync)
        sync.setSyncThreshold(
            timedelta(seconds=1.0 / (2.0 * self.fps))
        )

        device = pipeline.getDefaultDevice()
        rgb_has_autofocus = False

        for feature in device.getConnectedCameraFeatures():
            if feature.socket == rgb_socket:
                rgb_has_autofocus = bool(
                    getattr(
                        feature,
                        "hasAutofocusIC",
                        getattr(feature, "hasAutofocus", False),
                    )
                )
                break

        if rgb_has_autofocus:
            rgb_camera.initialControl.setAutoFocusMode(
                dai.CameraControl.AutoFocusMode.CONTINUOUS_PICTURE
            )

        rgb_output = rgb_camera.requestOutput(
            size=(self.rgb_width, self.rgb_height),
            fps=self.fps,
            enableUndistortion=True,
        )

        # The OAK-D Lite OV7251 stereo sensors are 640x480. Using their native
        # 4:3 aspect ratio matches the default 1280x960 RGB aspect ratio.
        left_output = left_camera.requestOutput(
            size=(640, 480),
            fps=self.fps,
        )
        right_output = right_camera.requestOutput(
            size=(640, 480),
            fps=self.fps,
        )

        left_output.link(stereo.left)
        right_output.link(stereo.right)

        # Align stereo depth to the RGB camera, then synchronize both messages.
        rgb_output.link(stereo.inputAlignTo)
        rgb_output.link(sync.inputs["rgb"])
        stereo.depth.link(sync.inputs["depth"])

        output_queue = sync.out.createOutputQueue(
            maxSize=1,
            blocking=False,
        )

        calibration = device.readCalibration()
        camera_matrix = np.asarray(
            calibration.getCameraIntrinsics(
                rgb_socket,
                self.rgb_width,
                self.rgb_height,
            ),
            dtype=np.float32,
        )

        if camera_matrix.shape != (3, 3):
            raise RuntimeError(
                f"Unexpected RGB camera matrix shape: {camera_matrix.shape}"
            )

        return pipeline, output_queue, camera_matrix

    def start(self) -> None:
        """Open the OAK camera and perform the one-time RGB-depth warmup.

        This method is idempotent: calling it again while the camera is running
        returns immediately and does not repeat the warmup.
        """
        with self._camera_lock:
            if self._started:
                return

            pipeline, output_queue, camera_matrix = self._create_pipeline()
            self._pipeline = pipeline
            self._output_queue = output_queue
            self._camera_matrix = camera_matrix

            try:
                pipeline.start()

                for _ in range(self.warmup_frames):
                    output_queue.get()

            except Exception:
                try:
                    pipeline.stop()
                except Exception:
                    pass

                self._pipeline = None
                self._output_queue = None
                self._camera_matrix = None
                raise

            self._started = True

    def camera_setup(self) -> None:
        """Start and warm up the camera once during ROS node initialization."""
        self.start()

    def capture_image(self) -> OAKCapture:
        """Return one synchronized RGB image and aligned depth map.

        The camera starts automatically on the first call. With the default
        portrait configuration, both arrays have shape ``(960, 540)`` in their
        first two dimensions.
        """
        # This is a safety fallback if camera_setup() was not called explicitly.
        # start() does nothing when the camera is already running, so warmup is
        # never repeated for each capture.
        self.start()

        with self._camera_lock:
            if self._output_queue is None or self._camera_matrix is None:
                raise RuntimeError("The OAK RGB-depth pipeline is unavailable")

            message_group = self._output_queue.get()
            color_frame = message_group["rgb"].getCvFrame()
            depth_frame = message_group["depth"].getFrame()
            camera_matrix = self._camera_matrix.copy()

        if color_frame is None or color_frame.size == 0:
            raise RuntimeError("The OAK camera returned an invalid RGB image")
        if depth_frame is None or depth_frame.size == 0:
            raise RuntimeError("The OAK camera returned an invalid depth map")
        if depth_frame.shape != color_frame.shape[:2]:
            raise RuntimeError(
                "RGB and aligned-depth shapes do not match: "
                f"RGB={color_frame.shape[:2]}, depth={depth_frame.shape}"
            )

        crop_offset = (0, 0)

        if self.use_portrait_crop:
            image_height, image_width = color_frame.shape[:2]
            x1, y1, x2, y2 = self._center_crop_bounds(
                image_width,
                image_height,
                9,
                16,
            )
            color_frame = color_frame[y1:y2, x1:x2]
            depth_frame = depth_frame[y1:y2, x1:x2]
            crop_offset = (x1, y1)

        return OAKCapture(
            image=np.ascontiguousarray(color_frame.copy()),
            depth_mm=np.ascontiguousarray(depth_frame.copy()),
            camera_matrix=camera_matrix,
            crop_offset=crop_offset,
        )

    def _accepted_class_ids(self) -> set[int] | None:
        """Resolve the optional target class name to model class IDs."""
        if self.target_class_name is None:
            return None

        requested_name = self.target_class_name.casefold()
        names = self.model.names

        if isinstance(names, dict):
            items = names.items()
        else:
            items = enumerate(names)

        accepted_ids = {
            int(class_id)
            for class_id, class_name in items
            if str(class_name).casefold() == requested_name
        }

        if not accepted_ids:
            raise ValueError(
                f"Class {self.target_class_name!r} is not in model.names: "
                f"{self.model.names}"
            )

        return accepted_ids

    def get_class_name(self, class_id: int) -> str:
        """Return the model's readable name for one numeric class ID."""
        names = self.model.names

        try:
            if isinstance(names, dict):
                return str(names[int(class_id)])
            return str(names[int(class_id)])
        except (KeyError, IndexError, TypeError) as error:
            raise ValueError(
                f"Class ID {class_id} is not in model.names: {names}"
            ) from error

    def _best_box(self, image: np.ndarray):
        """Return ``(best_box, class_id, YOLO result)``, or ``None``."""
        with self._model_lock:
            results = self.model.predict(
                source=image,
                conf=self.confidence_threshold,
                imgsz=self.inference_size,
                verbose=False,
            )

        if not results:
            self._save_annotated_image(image, None)
            return None

        result = results[0]
        boxes = result.boxes
        if boxes is None or len(boxes) == 0:
            self._save_annotated_image(image, result)
            return None

        confidences = boxes.conf.detach().cpu().numpy()
        class_ids = boxes.cls.detach().cpu().numpy().astype(int)
        candidate_indices = np.arange(len(boxes), dtype=int)
        accepted_class_ids = self._accepted_class_ids()

        if accepted_class_ids is not None:
            candidate_indices = candidate_indices[
                np.isin(class_ids, list(accepted_class_ids))
            ]

        if candidate_indices.size == 0:
            self._save_annotated_image(image, result)
            return None

        best_index = int(
            candidate_indices[
                np.argmax(confidences[candidate_indices])
            ]
        )
        return boxes[best_index], int(class_ids[best_index]), result

    def _save_annotated_image(
        self,
        image: np.ndarray,
        result,
        *,
        selected_box=None,
        coordinates_mm: tuple[float, float, float] | None = None,
    ) -> Path:
        """Save one inference image with YOLO boxes, labels and confidences.

        A frame with no accepted YOLO detections is still saved, but without
        boxes. For a valid 3D detection, X, Y and Z are drawn beside the
        selected box. Microseconds in the filename prevent overwriting images
        when captures occur close together.
        """
        if result is None:
            annotated_image = image.copy()
        else:
            # Ultralytics plot() returns a BGR image suitable for cv2.imwrite().
            annotated_image = result.plot()

        if coordinates_mm is not None:
            x_mm, y_mm, z_mm = coordinates_mm
            coordinate_lines = (
                f"X: {x_mm:.1f} mm",
                f"Y: {y_mm:.1f} mm",
                f"Z: {z_mm:.1f} mm",
            )

            image_height, image_width = annotated_image.shape[:2]
            font = cv2.FONT_HERSHEY_SIMPLEX
            font_scale = 0.55
            thickness = 2
            line_spacing = 6
            padding = 6

            text_sizes = [
                cv2.getTextSize(line, font, font_scale, thickness)[0]
                for line in coordinate_lines
            ]
            text_width = max(width for width, _ in text_sizes)
            text_height = max(height for _, height in text_sizes)
            block_width = text_width + 2 * padding
            block_height = (
                len(coordinate_lines) * text_height
                + (len(coordinate_lines) - 1) * line_spacing
                + 2 * padding
            )

            if selected_box is not None:
                box_coordinates = (
                    selected_box.xyxy[0]
                    .detach()
                    .cpu()
                    .numpy()
                    .astype(float)
                )
                box_x1, box_y1, _, box_y2 = box_coordinates
                block_x1 = int(round(box_x1))

                if box_y2 + 5 + block_height <= image_height:
                    block_y1 = int(round(box_y2)) + 5
                else:
                    block_y1 = int(round(box_y1)) - block_height - 5
            else:
                block_x1 = 5
                block_y1 = 5

            block_x1 = max(0, min(block_x1, image_width - block_width))
            block_y1 = max(0, min(block_y1, image_height - block_height))
            block_x2 = min(image_width - 1, block_x1 + block_width)
            block_y2 = min(image_height - 1, block_y1 + block_height)

            cv2.rectangle(
                annotated_image,
                (block_x1, block_y1),
                (block_x2, block_y2),
                (0, 0, 0),
                cv2.FILLED,
            )

            text_y = block_y1 + padding + text_height
            for line in coordinate_lines:
                cv2.putText(
                    annotated_image,
                    line,
                    (block_x1 + padding, text_y),
                    font,
                    font_scale,
                    (0, 255, 0),
                    thickness,
                    cv2.LINE_AA,
                )
                text_y += text_height + line_spacing

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        image_path = self.picture_directory / f"weed_{timestamp}.jpg"

        with self._save_lock:
            saved = cv2.imwrite(
                str(image_path),
                annotated_image,
                [cv2.IMWRITE_JPEG_QUALITY, 95],
            )

        if not saved:
            raise RuntimeError(f"Could not save annotated image: {image_path}")

        return image_path

    def detect_weed(self, capture: OAKCapture) -> DetectionResult | None:
        """Return ``(class_id, X, Y, Z)`` or ``None``.

        A small region around the best bounding box's center is used instead of
        one depth pixel. The median of its valid values makes the result less
        sensitive to stereo holes and isolated noisy measurements. Coordinates
        are expressed in millimetres in the RGB camera frame.
        """
        if not isinstance(capture, OAKCapture):
            raise TypeError(
                "capture must be the OAKCapture returned by capture_image()"
            )

        image = capture.image
        depth_frame = capture.depth_mm

        if image.ndim != 3 or image.shape[2] != 3 or image.size == 0:
            raise ValueError("capture.image must be a non-empty HxWx3 array")
        if depth_frame.ndim != 2 or depth_frame.size == 0:
            raise ValueError("capture.depth_mm must be a non-empty HxW array")
        if depth_frame.shape != image.shape[:2]:
            raise ValueError("The captured RGB and depth dimensions differ")
        if capture.camera_matrix.shape != (3, 3):
            raise ValueError("capture.camera_matrix must have shape 3x3")

        best_detection = self._best_box(image)
        if best_detection is None:
            return None

        box, class_id, prediction_result = best_detection

        x1_float, y1_float, x2_float, y2_float = (
            box.xyxy[0].detach().cpu().numpy().astype(float)
        )

        image_height, image_width = image.shape[:2]
        x1 = max(0, min(int(np.floor(x1_float)), image_width - 1))
        y1 = max(0, min(int(np.floor(y1_float)), image_height - 1))
        x2 = max(0, min(int(np.ceil(x2_float)), image_width - 1))
        y2 = max(0, min(int(np.ceil(y2_float)), image_height - 1))

        if x2 <= x1 or y2 <= y1:
            self._save_annotated_image(image, prediction_result)
            return None

        center_x = (x1 + x2) // 2
        center_y = (y1 + y2) // 2

        roi_half_width = max(
            3,
            int(round((x2 - x1) * self.depth_roi_fraction)),
        )
        roi_half_height = max(
            3,
            int(round((y2 - y1) * self.depth_roi_fraction)),
        )

        roi_x1 = max(0, center_x - roi_half_width)
        roi_x2 = min(image_width, center_x + roi_half_width + 1)
        roi_y1 = max(0, center_y - roi_half_height)
        roi_y2 = min(image_height, center_y + roi_half_height + 1)

        depth_roi = depth_frame[roi_y1:roi_y2, roi_x1:roi_x2]
        valid_depths = depth_roi[
            (depth_roi >= self.min_depth_mm)
            & (depth_roi <= self.max_depth_mm)
        ]

        if valid_depths.size == 0:
            self._save_annotated_image(image, prediction_result)
            return None

        z_mm = float(np.median(valid_depths))

        fx = float(capture.camera_matrix[0, 0])
        fy = float(capture.camera_matrix[1, 1])
        principal_x = float(capture.camera_matrix[0, 2])
        principal_y = float(capture.camera_matrix[1, 2])

        if fx <= 0.0 or fy <= 0.0:
            raise ValueError("The capture contains invalid camera intrinsics")

        # YOLO coordinates belong to the portrait crop. Add the crop offset to
        # recover the corresponding pixel in the full RGB calibration frame.
        full_center_x = center_x + capture.crop_offset[0]
        full_center_y = center_y + capture.crop_offset[1]

        x_mm = (full_center_x - principal_x) * z_mm / fx
        y_mm = (full_center_y - principal_y) * z_mm / fy

        self._save_annotated_image(
            image,
            prediction_result,
            selected_box=box,
            coordinates_mm=(x_mm, y_mm, z_mm),
        )

        return class_id, float(x_mm), float(y_mm), float(z_mm)

    def close(self) -> None:
        """Stop the OAK pipeline and release the USB device."""
        with self._camera_lock:
            pipeline = self._pipeline

            self._started = False
            self._pipeline = None
            self._output_queue = None
            self._camera_matrix = None

            if pipeline is not None:
                pipeline.stop()

    def __enter__(self) -> OAKWeedDetector:
        self.camera_setup()
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()
