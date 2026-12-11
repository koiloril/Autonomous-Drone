from __future__ import annotations

import cv2
import numpy as np

from ..models import LandingCandidate, MarkerDetection


class LandingSiteAdvisor:
    """Ranks visually simple image patches for demonstration only.

    Low edge density / low texture does NOT prove that a real landing zone is
    flat, clear, load-bearing, or free of wires/people. Results are advisory.
    """

    def __init__(self, grid_columns: int = 4, grid_rows: int = 3, patch_fraction: float = 0.22):
        self.grid_columns = grid_columns
        self.grid_rows = grid_rows
        self.patch_fraction = patch_fraction

    def rank_candidates(
        self,
        frame: np.ndarray,
        marker: MarkerDetection | None = None,
        limit: int = 5,
    ) -> list[LandingCandidate]:
        height, width = frame.shape[:2]
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        edges = cv2.Canny(gray, 70, 150)
        marker_exclusion = None
        if marker is not None:
            margin = max(30, int(min(width, height) * 0.08))
            marker_exclusion = (
                max(0, int(marker.center_x_px) - margin),
                max(0, int(marker.center_y_px) - margin),
                min(width, int(marker.center_x_px) + margin),
                min(height, int(marker.center_y_px) + margin),
            )

        patch_w = max(24, int(width * self.patch_fraction))
        patch_h = max(24, int(height * self.patch_fraction))
        candidates: list[LandingCandidate] = []
        for row in range(self.grid_rows):
            for col in range(self.grid_columns):
                cx = int((col + 0.5) * width / self.grid_columns)
                cy = int((row + 0.5) * height / self.grid_rows)
                x1 = max(0, min(width - patch_w, cx - patch_w // 2))
                y1 = max(0, min(height - patch_h, cy - patch_h // 2))
                x2, y2 = x1 + patch_w, y1 + patch_h
                if marker_exclusion:
                    mx1, my1, mx2, my2 = marker_exclusion
                    overlaps_marker = not (x2 < mx1 or x1 > mx2 or y2 < my1 or y1 > my2)
                    if overlaps_marker:
                        continue
                    # Keep candidate suggestions near the marker in image space.
                    # This is not a metric ground-distance estimate.
                    marker_cx = (mx1 + mx2) / 2.0
                    marker_cy = (my1 + my2) / 2.0
                    candidate_cx = (x1 + x2) / 2.0
                    candidate_cy = (y1 + y2) / 2.0
                    max_image_radius = 0.40 * float((width**2 + height**2) ** 0.5)
                    if ((candidate_cx - marker_cx) ** 2 + (candidate_cy - marker_cy) ** 2) ** 0.5 > max_image_radius:
                        continue
                edge_density = float(np.mean(edges[y1:y2, x1:x2] > 0))
                texture = float(cv2.Laplacian(gray[y1:y2, x1:x2], cv2.CV_64F).var())
                # Heuristic score only; no physical safety claim is made.
                score = 1.0 / (1.0 + 8.0 * edge_density + texture / 500.0)
                candidates.append(
                    LandingCandidate(
                        x_px=x1,
                        y_px=y1,
                        width_px=patch_w,
                        height_px=patch_h,
                        visual_score=score,
                    )
                )
        return sorted(candidates, key=lambda item: item.visual_score, reverse=True)[:limit]

    @staticmethod
    def draw_candidates(frame: np.ndarray, candidates: list[LandingCandidate]) -> np.ndarray:
        output = frame.copy()
        for rank, candidate in enumerate(candidates, start=1):
            x1, y1 = candidate.x_px, candidate.y_px
            x2, y2 = x1 + candidate.width_px, y1 + candidate.height_px
            cv2.rectangle(output, (x1, y1), (x2, y2), (255, 180, 0), 2)
            cv2.putText(
                output,
                f"visual #{rank}: {candidate.visual_score:.2f}",
                (x1 + 4, y1 + 18),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (255, 180, 0),
                1,
            )
        return output
