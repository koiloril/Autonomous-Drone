from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Settings:
    mavlink_connection: str = "udpin:127.0.0.1:14551"
    simulation_only: bool = True
    allow_flight_commands: bool = False
    marker_id: int = 25
    aruco_dictionary: str = "DICT_4X4_50"
    camera_index: int = 0
    waypoint_file: Path = Path("data/waypoints.example.json")
    telemetry_timeout_sec: float = 3.0
    waypoint_acceptance_radius_m: float = 2.5

    @classmethod
    def from_env(cls) -> "Settings":
        def as_bool(name: str, default: bool) -> bool:
            value = os.getenv(name)
            if value is None:
                return default
            return value.strip().lower() in {"1", "true", "yes", "on"}

        return cls(
            mavlink_connection=os.getenv("MAVLINK_CONNECTION", cls.mavlink_connection),
            simulation_only=as_bool("SIMULATION_ONLY", True),
            allow_flight_commands=as_bool("ALLOW_FLIGHT_COMMANDS", False),
            marker_id=int(os.getenv("ARUCO_MARKER_ID", "25")),
            aruco_dictionary=os.getenv("ARUCO_DICTIONARY", "DICT_4X4_50"),
            camera_index=int(os.getenv("CAMERA_INDEX", "0")),
            waypoint_file=Path(os.getenv("WAYPOINT_FILE", "data/waypoints.example.json")),
            telemetry_timeout_sec=float(os.getenv("TELEMETRY_TIMEOUT_SEC", "3.0")),
            waypoint_acceptance_radius_m=float(os.getenv("WAYPOINT_ACCEPTANCE_RADIUS_M", "2.5")),
        )

    def validate_sitl_endpoint(self) -> None:
        """Reject serial and non-local endpoints in this starter project."""
        if not self.simulation_only:
            raise RuntimeError(
                "This starter project is restricted to SITL. SIMULATION_ONLY must be true."
            )
        endpoint = self.mavlink_connection.lower()
        allowed_prefixes = ("udpin:127.0.0.1:",)
        if not endpoint.startswith(allowed_prefixes):
            raise RuntimeError(
                "Only local SITL UDP endpoints are allowed, for example "
                "udpin:127.0.0.1:14551. Serial and remote endpoints are blocked."
            )

    def require_flight_permission(self) -> None:
        self.validate_sitl_endpoint()
        if not self.allow_flight_commands:
            raise RuntimeError(
                "Flight commands are disabled. For SITL testing only, set "
                "ALLOW_FLIGHT_COMMANDS=true in .env and pass the --execute flag."
            )
