import pytest

from drone_app.landing.controller import LandingController, LandingEvidence


class FakeClient:
    def __init__(self):
        self.requested_mode = None

    def set_mode(self, mode):
        self.requested_mode = mode


def test_landing_is_blocked_without_independent_sensor_evidence():
    client = FakeClient()
    controller = LandingController(client)
    evidence = LandingEvidence(
        obstacle_free=True,
        slope_deg=2.0,
        measured_clearance_m=3.0,
        georeferenced_target_available=True,
        independent_sensor_confirmed=False,
        operator_approved=True,
    )

    with pytest.raises(RuntimeError, match="independent sensor confirmation"):
        controller.request_land(evidence)
    assert client.requested_mode is None


def test_landing_mode_requested_only_with_all_guard_conditions():
    client = FakeClient()
    controller = LandingController(client)
    evidence = LandingEvidence(
        obstacle_free=True,
        slope_deg=2.0,
        measured_clearance_m=3.0,
        georeferenced_target_available=True,
        independent_sensor_confirmed=True,
        operator_approved=True,
    )

    controller.request_land(evidence)
    assert client.requested_mode == "LAND"
