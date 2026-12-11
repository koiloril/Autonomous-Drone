from __future__ import annotations

from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class VehiclePosition:
    latitude: float
    longitude: float
    relative_altitude_m: float
    heading_deg: Optional[float] = None


@dataclass(frozen=True)
class Waypoint:
    latitude: float
    longitude: float
    altitude_m: float
    acceptance_radius_m: float = 2.5


@dataclass(frozen=True)
class MarkerDetection:
    marker_id: int
    center_x_px: float
    center_y_px: float
    corners: tuple[tuple[float, float], ...]
    area_px: float
    image_width: int
    image_height: int


@dataclass(frozen=True)
class LandingCandidate:
    x_px: int
    y_px: int
    width_px: int
    height_px: int
    visual_score: float
    verified_safe: bool = False
    note: str = "Visual suggestion only; not verified for flight."
