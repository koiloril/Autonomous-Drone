from __future__ import annotations

import threading
import time
from typing import Optional

from .models import VehiclePosition


class MavlinkClient:
    """Minimal MAVLink client. It never arms the vehicle or starts takeoff."""

    def __init__(self, endpoint: str, heartbeat_period_sec: float = 1.0):
        self.endpoint = endpoint
        self.heartbeat_period_sec = heartbeat_period_sec
        self.master = None
        self.mavutil = None
        self._heartbeat_thread: Optional[threading.Thread] = None
        self._heartbeat_stop = threading.Event()
        self.connected = False

    def connect(self, timeout_sec: float = 30.0) -> None:
        try:
            from pymavlink import mavutil
        except ImportError as exc:
            raise RuntimeError(
                "pymavlink is not installed. Run: pip install -r requirements.txt"
            ) from exc
        self.mavutil = mavutil
        print(f"[INFO] Connecting to {self.endpoint}")
        self.master = mavutil.mavlink_connection(
            self.endpoint,
            source_system=255,
            # Component 0 is reserved for broadcast TARGET_COMPONENT, not a
            # valid source component. This Python process acts as a companion
            # computer, so use the standard onboard-computer component ID (191).
            source_component=mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER,
            autoreconnect=False,
        )
        heartbeat = self.master.wait_heartbeat(timeout=timeout_sec)
        if heartbeat is None:
            raise TimeoutError(f"No MAVLink heartbeat received within {timeout_sec} seconds")

        # Do not rely on mavutil's default target_component (0 = broadcast).
        # Learn the actual autopilot IDs from the HEARTBEAT that connected us.
        source_system = int(heartbeat.get_srcSystem())
        source_component = int(heartbeat.get_srcComponent())
        if source_component == mavutil.mavlink.MAV_COMP_ID_ALL:
            raise RuntimeError(
                "Received HEARTBEAT with source component 0; this is invalid. "
                "Check the MAVLink mirror/UDP stream."
            )
        self.master.target_system = source_system
        self.master.target_component = source_component

        self.connected = True
        print(
            "[OK] Heartbeat received: "
            f"source_system={source_system}, source_component={source_component}; "
            f"target_system={self.master.target_system}, "
            f"target_component={self.master.target_component}"
        )
        self.request_basic_streams()
        self.start_heartbeat()

    def request_basic_streams(self) -> None:
        if not self.master:
            raise RuntimeError("Not connected")
        # Request common telemetry at 2 Hz. Some ArduPilot versions may ignore this
        # legacy request; the client still reads messages already being streamed.
        self.master.mav.request_data_stream_send(
            self.master.target_system,
            self.master.target_component,
            self.mavutil.mavlink.MAV_DATA_STREAM_ALL,
            2,
            1,
        )

    def start_heartbeat(self) -> None:
        if self._heartbeat_thread and self._heartbeat_thread.is_alive():
            return
        self._heartbeat_stop.clear()
        self._heartbeat_thread = threading.Thread(
            target=self._heartbeat_loop,
            name="mavlink-heartbeat",
            daemon=True,
        )
        self._heartbeat_thread.start()

    def _heartbeat_loop(self) -> None:
        while not self._heartbeat_stop.wait(self.heartbeat_period_sec):
            if not self.master:
                return
            try:
                self.master.mav.heartbeat_send(
                    self.mavutil.mavlink.MAV_TYPE_GCS,
                    self.mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0,
                    0,
                    self.mavutil.mavlink.MAV_STATE_ACTIVE,
                )
            except Exception as exc:  # noqa: BLE001 - background link may close
                print(f"[WARNING] Heartbeat sender stopped: {exc}")
                return

    def recv(self, message_type: str, timeout_sec: float = 3.0):
        if not self.master:
            raise RuntimeError("Not connected")
        message = self.master.recv_match(
            type=message_type,
            blocking=True,
            timeout=timeout_sec,
        )
        if message is None:
            raise TimeoutError(f"No {message_type} message within {timeout_sec} seconds")
        return message

    def get_position(self, timeout_sec: float = 3.0) -> VehiclePosition:
        msg = self.recv("GLOBAL_POSITION_INT", timeout_sec)
        heading = None if msg.hdg == 65535 else msg.hdg / 100.0
        return VehiclePosition(
            latitude=msg.lat / 1e7,
            longitude=msg.lon / 1e7,
            relative_altitude_m=msg.relative_alt / 1000.0,
            heading_deg=heading,
        )

    def get_heartbeat(self, timeout_sec: float = 3.0):
        return self.recv("HEARTBEAT", timeout_sec)

    def set_mode(self, mode_name: str, timeout_sec: float = 8.0) -> None:
        if not self.master:
            raise RuntimeError("Not connected")
        mapping = self.master.mode_mapping()
        name = mode_name.upper()
        if name not in mapping:
            raise ValueError(f"Mode {name} is not available. Available: {sorted(mapping)}")
        mode_id = mapping[name]
        self.master.mav.set_mode_send(
            self.master.target_system,
            self.mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id,
        )
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            hb = self.master.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
            if hb and int(hb.custom_mode) == int(mode_id):
                print(f"[OK] Flight mode: {name}")
                return
        raise TimeoutError(f"Autopilot did not confirm mode {name}")

    def goto_global_relative_alt(
        self,
        latitude: float,
        longitude: float,
        altitude_m: float,
    ) -> None:
        """Send a Guided position setpoint (vehicle must already be airborne)."""
        if not self.master:
            raise RuntimeError("Not connected")
        self.master.mav.set_position_target_global_int_send(
            int(time.monotonic() * 1000) & 0xFFFFFFFF,
            self.master.target_system,
            self.master.target_component,
            self.mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            0b0000110111111000,  # ignore velocity, acceleration, yaw and yaw rate
            int(latitude * 1e7),
            int(longitude * 1e7),
            float(altitude_m),
            0, 0, 0,
            0, 0, 0,
            0, 0,
        )

    def close(self) -> None:
        self._heartbeat_stop.set()
        if self._heartbeat_thread and self._heartbeat_thread.is_alive():
            self._heartbeat_thread.join(timeout=2.0)
        if self.master:
            try:
                self.master.close()
            except Exception:  # noqa: BLE001
                pass
        self.connected = False
