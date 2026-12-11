from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path

import cv2

from drone_app.config import Settings
from drone_app.landing.site_advisor import LandingSiteAdvisor
from drone_app.mavlink_client import MavlinkClient
from drone_app.mission import MissionRunner, load_waypoints
from drone_app.safety import print_failsafe_notes
from drone_app.telemetry import print_telemetry
from drone_app.vision.aruco_detector import ArucoDetector
from drone_app.vision.camera import Camera
from drone_app.vision.monitor import MarkerMonitor


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Autonomous Drone learning project (SITL-only starter)"
    )
    parser.add_argument("--env", default=".env", help="Path to .env config file")
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("check", help="Connect and print one GPS/altitude sample")
    sub.add_parser("telemetry", help="Continuously print telemetry")

    mission = sub.add_parser("mission", help="Preview or run the Guided waypoint route")
    mission.add_argument("--execute", action="store_true", help="Send flight commands to SITL")
    mission.add_argument("--route", default=None, help="Override waypoint JSON file")
    mission.add_argument("--no-rtl", action="store_true", help="Do not request RTL after route")
    mission.add_argument(
        "--watch-camera", action="store_true",
        help="Monitor camera during route; on marker detection, pause in LOITER (no auto-landing)",
    )

    rtl = sub.add_parser("rtl", help="Request RTL mode")
    rtl.add_argument("--execute", action="store_true", help="Send command to SITL")

    vision = sub.add_parser("vision", help="Open camera and detect configured ArUco marker")
    vision.add_argument("--camera", type=int, default=None, help="Camera index; defaults to .env")

    image = sub.add_parser("detect-image", help="Detect target marker in a still image")
    image.add_argument("image_path", help="Path to an image file")
    image.add_argument("--output", default="detected_marker.png", help="Annotated output image")

    return parser


def connect(settings: Settings) -> MavlinkClient:
    settings.validate_sitl_endpoint()
    client = MavlinkClient(settings.mavlink_connection)
    client.connect()
    return client


def command_check(settings: Settings) -> int:
    client = connect(settings)
    try:
        position = client.get_position(settings.telemetry_timeout_sec)
        print("\n[TELEMETRY]")
        print(f"Latitude:  {position.latitude:.7f}")
        print(f"Longitude: {position.longitude:.7f}")
        print(f"Altitude:  {position.relative_altitude_m:.2f} m (relative)")
        print(f"Heading:   {position.heading_deg if position.heading_deg is not None else 'n/a'}")
        print_failsafe_notes()
        return 0
    finally:
        client.close()


def command_telemetry(settings: Settings) -> int:
    client = connect(settings)
    try:
        print_failsafe_notes()
        print_telemetry(client)
    finally:
        client.close()
    return 0


def command_mission(settings: Settings, args: argparse.Namespace) -> int:
    route_path = Path(args.route) if args.route else settings.waypoint_file
    waypoints = load_waypoints(route_path, settings.waypoint_acceptance_radius_m)
    print(f"[MISSION] Loaded {len(waypoints)} waypoint(s) from {route_path}")
    for index, waypoint in enumerate(waypoints, start=1):
        print(
            f"  {index}. lat={waypoint.latitude:.7f}, lon={waypoint.longitude:.7f}, "
            f"alt={waypoint.altitude_m:.1f}m, radius={waypoint.acceptance_radius_m:.1f}m"
        )

    if not args.execute:
        print("\n[DRY RUN] No MAVLink commands were sent. Add --execute for SITL testing.")
        print("[SAFETY] The vehicle must already be airborne in SITL; this project does not arm/take off.")
        return 0

    settings.require_flight_permission()
    client = connect(settings)
    marker_monitor = None
    try:
        print_failsafe_notes()
        if args.watch_camera:
            marker_monitor = MarkerMonitor(
                settings.camera_index,
                settings.marker_id,
                settings.aruco_dictionary,
            )
            marker_monitor.start()
        runner = MissionRunner(client, settings.telemetry_timeout_sec)
        completed = runner.run_guided_waypoints(
            waypoints,
            return_home=not args.no_rtl,
            marker_monitor=marker_monitor,
        )
        if not completed:
            print("[MISSION] Route paused after marker detection. Review landing area manually in SITL.")
    finally:
        if marker_monitor is not None:
            marker_monitor.stop()
        client.close()
    return 0


def command_rtl(settings: Settings, args: argparse.Namespace) -> int:
    if not args.execute:
        print("[DRY RUN] No command sent. Add --execute to request RTL in SITL.")
        return 0
    settings.require_flight_permission()
    client = connect(settings)
    try:
        client.set_mode("RTL")
        print("[OK] RTL mode requested. Confirm vehicle behaviour in Mission Planner.")
    finally:
        client.close()
    return 0


def _draw_marker_center(frame, detection) -> None:
    cv2.putText(
        frame,
        f"Target ID {detection.marker_id} found at ({detection.center_x_px:.0f}, {detection.center_y_px:.0f})",
        (20, 30),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        (0, 255, 0),
        2,
    )


def command_vision(settings: Settings, camera_index: int | None) -> int:
    index = settings.camera_index if camera_index is None else camera_index
    camera = Camera(index)
    detector = ArucoDetector(settings.marker_id, settings.aruco_dictionary)
    advisor = LandingSiteAdvisor()
    camera.open()
    print(f"[VISION] Camera {index} opened. Target ArUco ID={settings.marker_id}. Press Q to quit.")
    print("[SAFETY] Candidate patches are visual suggestions only, not verified landing zones.")
    try:
        while True:
            frame = camera.read()
            detections = detector.detect(frame)
            annotated = detector.draw(frame, detections)
            if detections:
                for detection in detections:
                    print(
                        f"[ARUCO] id={detection.marker_id}, "
                        f"center=({detection.center_x_px:.1f},{detection.center_y_px:.1f}), "
                        f"area={detection.area_px:.0f}px"
                    )
                candidates = advisor.rank_candidates(frame, detections[0])
                annotated = advisor.draw_candidates(annotated, candidates)
                if candidates:
                    best = candidates[0]
                    _draw_marker_center(annotated, detections[0])
                    cv2.putText(
                        annotated,
                        f"Best VISUAL suggestion: x={best.x_px}, y={best.y_px} (not flight-safe)",
                        (20, 58),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (0, 180, 255),
                        2,
                    )
            cv2.imshow("AutonomousDrone - ArUco / landing-site advisor", annotated)
            if cv2.waitKey(1) & 0xFF in (ord("q"), ord("Q")):
                break
    finally:
        camera.close()
        cv2.destroyAllWindows()
    return 0


def command_detect_image(settings: Settings, args: argparse.Namespace) -> int:
    frame = cv2.imread(args.image_path)
    if frame is None:
        raise FileNotFoundError(f"Could not read image: {args.image_path}")
    detector = ArucoDetector(settings.marker_id, settings.aruco_dictionary)
    detections = detector.detect(frame)
    output = detector.draw(frame, detections)
    advisor = LandingSiteAdvisor()
    if detections:
        candidates = advisor.rank_candidates(frame, detections[0])
        output = advisor.draw_candidates(output, candidates)
        for item in detections:
            print(
                f"[ARUCO] id={item.marker_id}, center=({item.center_x_px:.1f}, "
                f"{item.center_y_px:.1f}), area={item.area_px:.0f}px"
            )
        if candidates:
            print(
                "[ADVISORY] Best visual patch: "
                f"x={candidates[0].x_px}, y={candidates[0].y_px}, "
                f"score={candidates[0].visual_score:.3f}. NOT flight-verified."
            )
    else:
        print(f"[INFO] Target marker ID {settings.marker_id} not found.")
    if not cv2.imwrite(args.output, output):
        raise RuntimeError(f"Could not write output image: {args.output}")
    print(f"[OK] Annotated image saved to {args.output}")
    return 0


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    env_path = Path(args.env)
    if env_path.exists():
        for raw_line in env_path.read_text(encoding="utf-8").splitlines():
            line = raw_line.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            key, value = line.split("=", 1)
            os.environ.setdefault(key.strip(), value.strip().strip("\"'"))
    settings = Settings.from_env()

    try:
        if args.command == "check":
            return command_check(settings)
        if args.command == "telemetry":
            return command_telemetry(settings)
        if args.command == "mission":
            return command_mission(settings, args)
        if args.command == "rtl":
            return command_rtl(settings, args)
        if args.command == "vision":
            return command_vision(settings, args.camera)
        if args.command == "detect-image":
            return command_detect_image(settings, args)
        parser.error("Unknown command")
    except KeyboardInterrupt:
        print("\n[INFO] Stopped by user")
        return 130
    except Exception as exc:  # noqa: BLE001 - command-line entrypoint
        print(f"[ERROR] {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
