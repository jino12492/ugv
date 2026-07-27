#!/usr/bin/env python3
import cv2
import numpy as np
import logging

try:
    from ultralytics import YOLO
    ULTRALYTICS_AVAILABLE = True
except ImportError:
    ULTRALYTICS_AVAILABLE = False


class PersonDetector:
    """
    YOLO-based Person Detector targeting class 0 ('person') in COCO.
    Supports PyTorch CUDA acceleration on Jetson Orin.
    """

    def __init__(self, model_name: str = 'yolov8n.pt', confidence_threshold: float = 0.50, device: str = 'cuda:0'):
        self.logger = logging.getLogger('PersonDetector')
        self.confidence_threshold = confidence_threshold
        self.device = device
        self.model = None

        if not ULTRALYTICS_AVAILABLE:
            self.logger.warning("Ultralytics library not installed! Using dummy/fallback detector.")
            return

        try:
            self.logger.info(f"Loading YOLO model '{model_name}' on device '{device}'...")
            self.model = YOLO(model_name)
            # Warm up model if possible
            dummy_img = np.zeros((480, 640, 3), dtype=np.uint8)
            self.model(dummy_img, device=self.device, verbose=False)
            self.logger.info("YOLO model loaded and warmed up successfully.")
        except Exception as e:
            self.logger.error(f"Failed to load YOLO model on {device}: {e}. Retrying on CPU...")
            try:
                self.device = 'cpu'
                self.model = YOLO(model_name)
                self.logger.info("YOLO model loaded successfully on CPU.")
            except Exception as ex:
                self.logger.error(f"Failed to load YOLO model on CPU: {ex}")
                self.model = None

    def detect(self, image: np.ndarray):
        """
        Detect persons in an RGB image.
        
        Args:
            image: BGR or RGB numpy image array.

        Returns:
            List of dicts containing:
            'bbox': [x1, y1, x2, y2]
            'confidence': float
            'class_id': 0
        """
        if image is None or image.size == 0 or self.model is None:
            return []

        try:
            results = self.model(image, device=self.device, verbose=False, classes=[0])
            detections = []
            for r in results:
                boxes = r.boxes
                for box in boxes:
                    conf = float(box.conf[0].cpu().numpy())
                    if conf >= self.confidence_threshold:
                        xyxy = box.xyxy[0].cpu().numpy().tolist()
                        detections.append({
                            'bbox': [int(xyxy[0]), int(xyxy[1]), int(xyxy[2]), int(xyxy[3])],
                            'confidence': conf,
                            'class_id': 0
                        })
            return detections
        except Exception as e:
            self.logger.error(f"Error during detection inference: {e}")
            return []
