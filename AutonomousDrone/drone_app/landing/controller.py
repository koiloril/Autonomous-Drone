from __future__ import annotations

from dataclasses import dataclass

from ..mavlink_client import MavlinkClient


@dataclass(frozen=True)
class LandingEvidence:
    """Evidence must come from calibrated range/depth sensing and georeferencing."""

    obstacle_free: bool
    slope_deg: float
    measured_clearance_m: float
    georeferenced_target_available: bool
    independent_sensor_confirmed: bool
    operator_approved: bool


class LandingController:
    """Guarded landing-mode request; visual-only candidates are never accepted."""

    def __init__(self, client: MavlinkClient):
        self.client = client

    def request_land(
        self,
        evidence: LandingEvidence,
        max_slope_deg: float = 8.0,
        min_clearance_m: float = 2.0,
    ) -> None:
        checks = {
            "obstacle-free area": evidence.obstacle_free,
            "slope within limit": 0 <= evidence.slope_deg <= max_slope_deg,
            "measured clearance above configured minimum": evidence.measured_clearance_m >= min_clearance_m,
            "target georeferenced": evidence.georeferenced_target_available,
            "independent sensor confirmation": evidence.independent_sensor_confirmed,
            "operator approval": evidence.operator_approved,
        }
        failed = [name for name, passed in checks.items() if not passed]
        if failed:
            raise RuntimeError(
                "Landing blocked: missing/failed safety checks: " + ", ".join(failed)
            )
        self.client.set_mode("LAND")
