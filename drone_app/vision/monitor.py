from __future__ import annotations

import threading
import time
from typing import Optional

from ..models import LandingCandidate, MarkerDetection
from ..landing.site_advisor import LandingSiteAdvisor
from .aruco_detector import ArucoDetector
from .camera import Camera
from .simulated_camera import EndOfFrameSequence


class MarkerMonitor:
    """Monitor a camera-like frame source and signal when the target ArUco appears.

    By default, this uses a physical OpenCV camera. Tests and camera-free demos
    may inject another source (for example ``SimulatedCamera``) implementing
    ``open()``, ``read()``, and ``close()``.
    """

    def __init__(
        self,
        camera_index: int,
        marker_id: int,
        dictionary_name: str,
        camera_source=None,
    ):
        self.camera = camera_source if camera_source is not None else Camera(camera_index)
        self.detector = ArucoDetector(marker_id, dictionary_name)
        self.advisor = LandingSiteAdvisor()
        self.detected = threading.Event()
        self.failed = threading.Event()
        self.finished = threading.Event()
        self.detection: Optional[MarkerDetection] = None
        self.candidates: list[LandingCandidate] = []
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        self.camera.open()
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="aruco-monitor", daemon=True)
        self._thread.start()
        print("[VISION] Marker monitoring active")

    def _run(self) -> None:
        try:
            while not self._stop.is_set() and not self.detected.is_set():
                try:
                    frame = self.camera.read()
                except EndOfFrameSequence:
                    self.finished.set()
                    print("[VISION] Image sequence finished; target marker was not detected")
                    return

                detections = self.detector.detect(frame)
                if detections:
                    self.detection = detections[0]
                    # Signal the mission loop immediately. The optional visual
                    # patch-ranking step must not delay the LOITER request.
                    self.detected.set()
                    print(
                        f"[VISION] Target ArUco {self.detection.marker_id} detected; "
                        f"image center=({self.detection.center_x_px:.0f},"
                        f"{self.detection.center_y_px:.0f}) px"
                    )
                    try:
                        self.candidates = self.advisor.rank_candidates(frame, self.detection)
                        if self.candidates:
                            best = self.candidates[0]
                            print(
                                f"[VISION] Best image-only patch suggestion: "
                                f"x={best.x_px}, y={best.y_px}, score={best.visual_score:.3f}. "
                                "This is NOT a verified landing site."
                            )
                    except Exception as exc:  # noqa: BLE001 - advisory is non-critical
                        print(f"[VISION WARNING] Optional image patch analysis failed: {exc}")
                    return
        except Exception as exc:  # noqa: BLE001 - monitor reports source/detector failures
            print(f"[VISION WARNING] Camera monitor stopped: {exc}")
            self.failed.set()
        finally:
            self.finished.set()

    def stop(self) -> None:
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self.camera.close()
