from __future__ import annotations

import threading
from types import SimpleNamespace

from drone_app.mission import MissionRunner
from drone_app.models import VehiclePosition, Waypoint


class FakeMonitor:
    def __init__(self):
        self.detected = threading.Event()
        self.failed = threading.Event()
        self.finished = threading.Event()


class FakeClient:
    connected = True

    def __init__(self, on_goto=None):
        self.on_goto = on_goto
        self.mode_calls = []
        self.goto_calls = []

    def get_heartbeat(self, timeout_sec=3.0):
        return SimpleNamespace(base_mode=128)  # MAV_MODE_FLAG_SAFETY_ARMED

    def get_position(self, timeout_sec=3.0):
        return VehiclePosition(0.0, 0.0, 10.0, 0.0)

    def set_mode(self, mode):
        self.mode_calls.append(mode)

    def goto_global_relative_alt(self, latitude, longitude, altitude_m):
        self.goto_calls.append((latitude, longitude, altitude_m))
        if self.on_goto:
            self.on_goto()


def route():
    return [
        Waypoint(0.0001, 0.0001, 10.0, 3.0),
        Waypoint(0.0002, 0.0002, 10.0, 3.0),
    ]


def test_marker_detected_mid_route_requests_loiter_and_stops_waypoints():
    monitor = FakeMonitor()
    client = FakeClient(on_goto=monitor.detected.set)
    runner = MissionRunner(client)

    completed = runner.run_guided_waypoints(
        route(), return_home=True, max_wait_per_waypoint_sec=1.0,
        marker_monitor=monitor,
    )

    assert completed is False
    assert client.goto_calls == [(0.0001, 0.0001, 10.0)]
    assert client.mode_calls == ["GUIDED", "LOITER"]
    assert "RTL" not in client.mode_calls


def test_finished_camera_without_target_requests_loiter_before_guided_route():
    monitor = FakeMonitor()
    monitor.finished.set()
    client = FakeClient()
    runner = MissionRunner(client)

    completed = runner.run_guided_waypoints(
        route(), return_home=True, marker_monitor=monitor,
    )

    assert completed is False
    assert client.goto_calls == []
    assert client.mode_calls == ["LOITER"]


def test_camera_error_requests_loiter_before_guided_route():
    monitor = FakeMonitor()
    monitor.failed.set()
    client = FakeClient()
    runner = MissionRunner(client)

    completed = runner.run_guided_waypoints(
        route(), return_home=True, marker_monitor=monitor,
    )

    assert completed is False
    assert client.goto_calls == []
    assert client.mode_calls == ["LOITER"]
