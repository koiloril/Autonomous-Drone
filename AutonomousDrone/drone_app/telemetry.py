from __future__ import annotations

from .mavlink_client import MavlinkClient


def print_telemetry(client: MavlinkClient, interval_sec: float = 1.0) -> None:
    """Print GPS/altitude/heading samples until Ctrl+C."""
    import time

    print("[INFO] Telemetry monitor started. Press Ctrl+C to stop.")
    while True:
        try:
            position = client.get_position(timeout_sec=3.0)
            print(
                f"GPS {position.latitude:.7f}, {position.longitude:.7f} | "
                f"relative altitude {position.relative_altitude_m:.1f} m | "
                f"heading {position.heading_deg if position.heading_deg is not None else 'n/a'}"
            )
        except TimeoutError as exc:
            print(f"[WARNING] {exc}. Check SITL output/UDP port.")
        time.sleep(interval_sec)
