"""Camera-free image source for testing the ArUco vision pipeline.

This class does NOT connect to a physical camera or to ArduPilot SITL video.
It supplies a finite sequence of synthetic OpenCV frames so the detector can
be tested without a webcam.
"""

from __future__ import annotations

import time
from pathlib import Path
from typing import Sequence

import cv2
import numpy as np


class EndOfFrameSequence(EOFError):
    """Raised when a non-looping simulated image sequence has ended."""


class SimulatedCamera:
    """A camera-like source backed by image files or generated demo frames.

    Parameters
    ----------
    image_paths:
        Ordered image paths to play as frames. Paths are resolved relative to
        the current working directory, unless absolute.
    frame_interval_sec:
        Delay between frames. Use 0 for fastest playback.
    loop:
        If True, restart from the first frame after the last one.
    """

    def __init__(
        self,
        image_paths: Sequence[str | Path],
        frame_interval_sec: float = 0.5,
        loop: bool = False,
    ) -> None:
        if not image_paths:
            raise ValueError("image_paths must contain at least one image path")
        if frame_interval_sec < 0:
            raise ValueError("frame_interval_sec cannot be negative")

        self.image_paths = [Path(path) for path in image_paths]
        self.frame_interval_sec = float(frame_interval_sec)
        self.loop = bool(loop)
        self._frames: list[np.ndarray] = []
        self._frame_index = 0
        self._opened = False

    @classmethod
    def demo(
        cls,
        frame_interval_sec: float = 1.0,
        loop: bool = False,
        image_size: int = 800,
    ) -> "SimulatedCamera":
        """Create a three-frame demo: no marker, wrong ID 26, target ID 25."""
        if image_size < 300:
            raise ValueError("image_size must be at least 300 pixels")
        if frame_interval_sec < 0:
            raise ValueError("frame_interval_sec cannot be negative")

        instance = cls.__new__(cls)
        instance.image_paths = []
        instance.frame_interval_sec = float(frame_interval_sec)
        instance.loop = bool(loop)
        instance._frames = instance._build_demo_frames(image_size)
        instance._frame_index = 0
        instance._opened = False
        return instance

    @staticmethod
    def _build_demo_frames(image_size: int) -> list[np.ndarray]:
        if not hasattr(cv2, "aruco"):
            raise RuntimeError(
                "OpenCV ArUco is unavailable. Install opencv-contrib-python."
            )

        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        marker_size = min(420, image_size - 100)
        margin = (image_size - marker_size) // 2

        # Frame 1: blank scene (no marker).
        blank = np.full((image_size, image_size, 3), 235, dtype=np.uint8)

        def make_marker_frame(marker_id: int) -> np.ndarray:
            marker = cv2.aruco.generateImageMarker(
                dictionary, marker_id, marker_size
            )
            frame = np.full((image_size, image_size, 3), 235, dtype=np.uint8)
            frame[margin : margin + marker_size,
                  margin : margin + marker_size] = cv2.cvtColor(
                      marker, cv2.COLOR_GRAY2BGR
                  )
            return frame

        # Frame 2: non-target marker. Frame 3: configured target marker.
        return [blank, make_marker_frame(26), make_marker_frame(25)]

    def open(self) -> None:
        """Load all image files into memory and reset playback."""
        if self._opened:
            return

        if not self._frames:
            loaded: list[np.ndarray] = []
            for path in self.image_paths:
                frame = cv2.imread(str(path), cv2.IMREAD_COLOR)
                if frame is None:
                    raise FileNotFoundError(
                        f"Cannot read simulated camera image: {path.resolve()}"
                    )
                loaded.append(frame)
            self._frames = loaded

        if not self._frames:
            raise RuntimeError("Simulated camera has no frames to play")

        self._frame_index = 0
        self._opened = True
        print(f"[SIM CAMERA] Opened image sequence ({len(self._frames)} frames)")

    def read(self) -> np.ndarray:
        """Return the next BGR frame, like cv2.VideoCapture.read()."""
        if not self._opened:
            raise RuntimeError("Simulated camera is not open; call open() first")

        if self._frame_index >= len(self._frames):
            if self.loop:
                self._frame_index = 0
            else:
                raise EndOfFrameSequence("Simulated camera sequence finished")

        frame = self._frames[self._frame_index].copy()
        self._frame_index += 1

        if self.frame_interval_sec:
            time.sleep(self.frame_interval_sec)

        return frame

    def close(self) -> None:
        """Stop playback and release loaded frames."""
        self._opened = False
        self._frames.clear()
        self._frame_index = 0
        print("[SIM CAMERA] Closed")

    def __enter__(self) -> "SimulatedCamera":
        self.open()
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()


def _run_demo() -> int:
    """Run the camera-free demo and exercise the project's ArUco detector."""
    # Import inside the function so SimulatedCamera can also be reused
    # independently of the rest of the application.
    from .aruco_detector import ArucoDetector

    camera = SimulatedCamera.demo(frame_interval_sec=1.0, loop=False)
    detector = ArucoDetector(marker_id=25, dictionary_name="DICT_4X4_50")
    frame_number = 0

    with camera:
        while True:
            try:
                frame = camera.read()
            except EndOfFrameSequence:
                break

            frame_number += 1
            detections = detector.detect(frame)
            if detections:
                for item in detections:
                    print(
                        f"[ARUCO] Target ID {item.marker_id} detected "
                        f"on simulated frame {frame_number}; "
                        f"center=({item.center_x_px:.1f}, {item.center_y_px:.1f})"
                    )
            else:
                print(
                    f"[SIM CAMERA] Target ID 25 not found on frame {frame_number}"
                )

    print("[SIM CAMERA] Demo finished. No physical camera or flight commands used.")
    return 0


if __name__ == "__main__":
    raise SystemExit(_run_demo())
