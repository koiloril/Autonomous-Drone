from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from ..models import MarkerDetection


@dataclass
class ArucoDetector:
    marker_id: int = 25
    dictionary_name: str = "DICT_4X4_50"

    def __post_init__(self) -> None:
        if not hasattr(cv2, "aruco"):
            raise RuntimeError(
                "OpenCV ArUco module is missing. Install opencv-contrib-python, not opencv-python."
            )
        dictionary_id = getattr(cv2.aruco, self.dictionary_name, None)
        if dictionary_id is None:
            available = [name for name in dir(cv2.aruco) if name.startswith("DICT_")]
            raise ValueError(
                f"Unknown ArUco dictionary {self.dictionary_name}. Examples: {available[:8]}"
            )
        dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
        parameters = cv2.aruco.DetectorParameters()
        self._detector = cv2.aruco.ArucoDetector(dictionary, parameters)

    def detect(self, frame: np.ndarray) -> list[MarkerDetection]:
        corners, ids, _rejected = self._detector.detectMarkers(frame)
        if ids is None:
            return []
        height, width = frame.shape[:2]
        results: list[MarkerDetection] = []
        for corner_array, marker_id in zip(corners, ids.flatten().tolist()):
            if int(marker_id) != self.marker_id:
                continue
            points = corner_array.reshape(4, 2)
            center = points.mean(axis=0)
            area = float(cv2.contourArea(points.astype(np.float32)))
            results.append(
                MarkerDetection(
                    marker_id=int(marker_id),
                    center_x_px=float(center[0]),
                    center_y_px=float(center[1]),
                    corners=tuple((float(x), float(y)) for x, y in points),
                    area_px=area,
                    image_width=width,
                    image_height=height,
                )
            )
        return results

    @staticmethod
    def draw(frame: np.ndarray, detections: list[MarkerDetection]) -> np.ndarray:
        output = frame.copy()
        for detection in detections:
            points = np.array(detection.corners, dtype=np.int32).reshape((-1, 1, 2))
            cv2.polylines(output, [points], True, (0, 255, 0), 2)
            center = (int(detection.center_x_px), int(detection.center_y_px))
            cv2.circle(output, center, 4, (0, 0, 255), -1)
            cv2.putText(
                output,
                f"ArUco ID {detection.marker_id}",
                (center[0] + 8, center[1] - 8),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 255, 0),
                2,
            )
        return output
