import pytest

from drone_app.config import Settings


def test_default_endpoint_is_local_sitl():
    settings = Settings()
    settings.validate_sitl_endpoint()


def test_rejects_serial_endpoint():
    settings = Settings(mavlink_connection="COM3", simulation_only=True)
    with pytest.raises(RuntimeError):
        settings.validate_sitl_endpoint()


def test_flight_commands_disabled_by_default():
    settings = Settings()
    with pytest.raises(RuntimeError):
        settings.require_flight_permission()
