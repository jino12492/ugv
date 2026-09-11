# Copyright 2026 wlsgur0317
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Pure-Python person-detector backend abstraction.

This module intentionally contains NO ROS imports so it can be unit
tested with plain pytest, without sourcing a ROS environment.

Backends are honest about validation status: a backend is only
"validated" once it has actually produced a real inference result
successfully at least once. In this environment there is no camera
and no model weights available, so the default (and only reliably
usable) backend is :class:`NullBackend`, which never claims to have
detected (or not detected) anything -- it simply never ran inference.

Note on range/3D fusion: this module (and the node that uses it) does
NOT estimate 3D distance/range for detections. Any future fusion of
these 2D image detections with 2D LiDAR range data is NOT validated
and must not be assumed to work.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
import logging
import os

logger = logging.getLogger(__name__)


@dataclass
class Detection:
    """
    A single 2D person detection in pixel coordinates.

    x, y: center of the bounding box, in pixels (floats).
    w, h: width/height of the bounding box, in pixels (floats).
    score: detection confidence in [0, 1].
    class_id: integer class id from the underlying model.
    class_label: human readable class label (e.g. "person").
    """

    x: float
    y: float
    w: float
    h: float
    score: float
    class_id: int
    class_label: str


class DetectorUnavailable(Exception):
    """Raised when a backend cannot be constructed/used in this environment."""


class DetectorBackend(ABC):
    """Abstract interface for a person-detection backend."""

    @property
    @abstractmethod
    def name(self) -> str:
        """Short machine-readable backend name."""

    @property
    @abstractmethod
    def is_validated(self) -> bool:
        """
        Whether this backend has been proven to run real inference.

        Must return False until a real inference call has actually
        succeeded at least once on this instance.
        """

    @abstractmethod
    def detect(self, image_bgr) -> list:
        """
        Run detection on a BGR image (as produced by cv_bridge).

        Returns a list of :class:`Detection`. An empty list must never
        be interpreted as "no person present" unless ``is_validated``
        is True -- for unvalidated backends it only means "no
        inference was run".
        """


class NullBackend(DetectorBackend):
    """
    Default backend: performs no inference at all.

    IMPORTANT: ``detect()`` always returns an empty list. This means
    "no inference was run" -- it does NOT mean "no person present" in
    the image. Callers (and diagnostics) must treat this backend as
    permanently unvalidated.
    """

    def __init__(self) -> None:
        pass

    @property
    def name(self) -> str:
        return 'null'

    @property
    def is_validated(self) -> bool:
        return False

    def detect(self, image_bgr) -> list:
        # No inference performed. An empty return here means "no
        # inference was run", NOT "no person present".
        return []


class OnnxYoloBackend(DetectorBackend):
    """
    YOLO-style ONNX Runtime backend.

    This backend is expected to be UNREACHABLE in the current
    environment: onnxruntime is not installed and no weights file is
    available. It is implemented honestly (standard YOLO
    pre/post-processing) so it can be exercised later once a real
    camera and weights are available, but it must never be assumed to
    work without having actually been run and validated on real
    hardware.
    """

    def __init__(self, weights_path: str, score_threshold: float = 0.5,
                 input_size: int = 640) -> None:
        if not weights_path:
            raise DetectorUnavailable(
                'OnnxYoloBackend requires a non-empty weights_path')
        if not os.path.isfile(weights_path):
            raise DetectorUnavailable(
                f'ONNX weights file not found: {weights_path}')

        try:
            import onnxruntime  # noqa: F401
        except ImportError as exc:
            raise DetectorUnavailable(
                'onnxruntime is not installed in this environment'
            ) from exc

        self._onnxruntime = onnxruntime
        self._weights_path = weights_path
        self._score_threshold = score_threshold
        self._input_size = input_size
        self._session = None
        self._validated = False

        try:
            self._session = onnxruntime.InferenceSession(
                weights_path, providers=['CPUExecutionProvider'])
        except Exception as exc:  # pragma: no cover - unreachable here
            raise DetectorUnavailable(
                f'Failed to load ONNX session from {weights_path}: {exc}'
            ) from exc

    @property
    def name(self) -> str:
        return 'onnx_yolo'

    @property
    def is_validated(self) -> bool:
        return self._validated

    def _preprocess(self, image_bgr):
        import numpy as np

        h, w = image_bgr.shape[:2]
        size = self._input_size
        scale = min(size / w, size / h)
        nw, nh = int(w * scale), int(h * scale)

        try:
            import cv2
            resized = cv2.resize(image_bgr, (nw, nh))
        except Exception:  # pragma: no cover - unreachable here
            resized = image_bgr

        canvas = np.zeros((size, size, 3), dtype=np.uint8)
        canvas[0:nh, 0:nw] = resized[0:nh, 0:nw]

        blob = canvas[:, :, ::-1].astype(np.float32) / 255.0
        blob = blob.transpose(2, 0, 1)[None, ...]
        return blob, scale

    def _postprocess(self, outputs, scale) -> list:
        import numpy as np

        detections = []
        preds = np.array(outputs[0])
        if preds.ndim == 3:
            preds = preds[0]

        for row in preds:
            if row.shape[0] < 6:
                continue
            cx, cy, w, h, obj_conf = row[:5]
            class_scores = row[5:]
            class_id = int(np.argmax(class_scores))
            score = float(obj_conf * class_scores[class_id])
            if score < self._score_threshold:
                continue
            detections.append(
                Detection(
                    x=float(cx / scale),
                    y=float(cy / scale),
                    w=float(w / scale),
                    h=float(h / scale),
                    score=score,
                    class_id=class_id,
                    class_label='person' if class_id == 0 else str(class_id),
                )
            )
        return detections

    def detect(self, image_bgr) -> list:
        if self._session is None:
            raise DetectorUnavailable('ONNX session not initialized')

        blob, scale = self._preprocess(image_bgr)
        input_name = self._session.get_inputs()[0].name
        outputs = self._session.run(None, {input_name: blob})
        detections = self._postprocess(outputs, scale)
        # Only mark validated once real inference has actually
        # succeeded end-to-end.
        self._validated = True
        return detections


def make_backend(kind: str, weights_path) -> DetectorBackend:
    """
    Construct a backend, falling back to NullBackend on any failure.

    This never raises: any problem constructing the requested backend
    (unknown kind, missing dependency, missing weights, etc.) is
    logged and results in a NullBackend being returned instead.
    """
    kind = (kind or 'null').lower()

    if kind == 'null':
        return NullBackend()

    if kind == 'onnx':
        try:
            return OnnxYoloBackend(weights_path or '')
        except DetectorUnavailable as exc:
            logger.warning(
                'onnx backend unavailable (%s); falling back to null backend',
                exc,
            )
            return NullBackend()
        except Exception as exc:  # pragma: no cover - defensive
            logger.warning(
                'unexpected error constructing onnx backend (%s); '
                'falling back to null backend',
                exc,
            )
            return NullBackend()

    logger.warning(
        "unknown detector backend kind '%s'; falling back to null backend",
        kind,
    )
    return NullBackend()
