
from pymavlink import mavutil
import time

connection = mavutil.mavlink_connection(
    "udpin:127.0.0.1:14551",
    source_system=255
)

print("[INFO] Listening for HEARTBEAT...")

deadline = time.monotonic() + 10

while time.monotonic() < deadline:
    msg = connection.recv_match(
        type="HEARTBEAT",
        blocking=True,
        timeout=1
    )

    if msg is None:
        continue

    print(
        f"System ID: {msg.get_srcSystem()} | "
        f"Component ID: {msg.get_srcComponent()} | "
        f"Vehicle type: {msg.type} | "
        f"Autopilot: {msg.autopilot} | "
        f"Mode: {msg.custom_mode}"
    )

connection.close()

print("[INFO] Diagnostic finished")
