from __future__ import annotations

import json
import time
from pathlib import Path

from .geometry import haversine_m
from .mavlink_client import MavlinkClient
from .models import Waypoint


def load_waypoints(path: Path, default_radius_m: float) -> list[Waypoint]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    waypoints = []
    for index, item in enumerate(payload.get("waypoints", []), start=1):
        lat = float(item["latitude"])
        lon = float(item["longitude"])
        alt = float(item["altitude_m"])
        if not (-90 <= lat <= 90 and -180 <= lon <= 180):
            raise ValueError(f"Waypoint {index}: invalid latitude/longitude")
        if not (1 <= alt <= 120):
            raise ValueError(
                f"Waypoint {index}: altitude must be 1..120 m in this SITL training example"
            )
        radius = float(item.get("acceptance_radius_m", default_radius_m))
        if radius <= 0:
            raise ValueError(f"Waypoint {index}: acceptance radius must be positive")
        waypoints.append(Waypoint(lat, lon, alt, radius))
    if not waypoints:
        raise ValueError("Route file contains no waypoints")
    return waypoints


class MissionRunner:
    def __init__(self, client: MavlinkClient, telemetry_timeout_sec: float = 3.0):
        self.client = client
        self.telemetry_timeout_sec = telemetry_timeout_sec

    def run_guided_waypoints(
        self,
        waypoints: list[Waypoint],
        return_home: bool = True,
        max_wait_per_waypoint_sec: float = 180.0,
        marker_monitor=None,
    ) -> bool:
        if not self.client.connected:
            raise RuntimeError("MAVLink client is not connected")
        print(
            "[SAFETY] Vehicle must already be armed and airborne in SITL. "
            "This mission does not arm motors or take off."
        )
        heartbeat = self.client.get_heartbeat(timeout_sec=self.telemetry_timeout_sec)
        armed_flag = bool(
            heartbeat.base_mode & 128  # MAV_MODE_FLAG_SAFETY_ARMED
        )
        current_position = self.client.get_position(self.telemetry_timeout_sec)
        if not armed_flag:
            raise RuntimeError("Vehicle is not armed. Arm/take off manually in SITL first.")
        if current_position.relative_altitude_m < 1.0:
            raise RuntimeError("Vehicle is not airborne (relative altitude < 1 m). Mission aborted.")
        # If the vision source has already failed, ended, or found the marker
        # during preflight, do not start/restart Guided waypoint navigation.
        monitor_reason = self._monitor_stop_reason(marker_monitor)
        if monitor_reason:
            self._pause_for_marker(monitor_reason)
            return False

        self.client.set_mode("GUIDED")

        for index, waypoint in enumerate(waypoints, start=1):
            monitor_reason = self._monitor_stop_reason(marker_monitor)
            if monitor_reason:
                self._pause_for_marker(monitor_reason)
                return False
            print(
                f"[MISSION] Waypoint {index}/{len(waypoints)}: "
                f"{waypoint.latitude:.7f}, {waypoint.longitude:.7f}, "
                f"alt={waypoint.altitude_m:.1f}m"
            )
            self.client.goto_global_relative_alt(
                waypoint.latitude,
                waypoint.longitude,
                waypoint.altitude_m,
            )
            deadline = time.monotonic() + max_wait_per_waypoint_sec
            reached = False
            while time.monotonic() < deadline:
                monitor_reason = self._monitor_stop_reason(marker_monitor)
                if monitor_reason:
                    self._pause_for_marker(monitor_reason)
                    return False
                position = self.client.get_position(self.telemetry_timeout_sec)
                # The monitor runs in another thread; check again after a
                # potentially blocking telemetry read before evaluating progress.
                monitor_reason = self._monitor_stop_reason(marker_monitor)
                if monitor_reason:
                    self._pause_for_marker(monitor_reason)
                    return False
                distance = haversine_m(
                    position.latitude,
                    position.longitude,
                    waypoint.latitude,
                    waypoint.longitude,
                )
                altitude_error = abs(position.relative_altitude_m - waypoint.altitude_m)
                print(
                    f"[MISSION] distance={distance:.1f}m, "
                    f"altitude_error={altitude_error:.1f}m"
                )
                if distance <= waypoint.acceptance_radius_m and altitude_error <= 1.5:
                    reached = True
                    break
                time.sleep(1.0)
            if not reached:
                raise TimeoutError(
                    f"Waypoint {index} not reached in {max_wait_per_waypoint_sec} seconds"
                )
            print(f"[MISSION] Waypoint {index} reached")

        # Do not let a marker event arriving as the final waypoint completes
        # get lost to the normal end-of-route RTL transition.
        monitor_reason = self._monitor_stop_reason(marker_monitor)
        if monitor_reason:
            self._pause_for_marker(monitor_reason)
            return False

        if return_home:
            print("[MISSION] Route complete. Switching to RTL.")
            self.client.set_mode("RTL")
        return True

    @staticmethod
    def _monitor_stop_reason(marker_monitor) -> str | None:
        if marker_monitor is None:
            return None
        if marker_monitor.failed.is_set():
            return "Camera monitor failed"
        if marker_monitor.detected.is_set():
            return "Target marker detected"
        if marker_monitor.finished.is_set():
            return "Camera source ended without detecting the target marker"
        return None

    def _pause_for_marker(self, reason: str) -> None:
        print(
            f"[MISSION] {reason}. Stopping waypoint progression and requesting LOITER. "
            "Automatic landing is blocked until a calibrated and independently "
            "verified landing-zone system is available."
        )
        self.client.set_mode("LOITER")
