"""Safety gates and operator-facing checks for SITL training."""


def print_failsafe_notes() -> None:
    print("\n[SAFETY] Important failsafe notes:")
    print("  1. Configure and test ArduCopter GCS failsafe in SITL (FS_GCS_ENABLE).")
    print("  2. RTL requires a valid home position and usable navigation estimate.")
    print("  3. Loss of this Python UDP stream is not automatically proof that the GCS link is lost.")
    print("  4. If Mission Planner continues sending GCS heartbeats, it may keep the GCS failsafe alive.")
    print("  5. Never test failsafe for the first time on a real aircraft.")
