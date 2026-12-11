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
from drone_app.vision.simulated_camera import SimulatedCamera


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Autonomous Drone learning project (SITL-only starter)"
    )
    parser.add_argument("--env", default=".env", help="Path to .env config file")
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("check", help="Connect and print one GPS/altitude sample")
    sub.add_parser("telemetry", help="Continuously print telemetry")

    simulated_mission = sub.add_parser(
        "simulate-mission",
        help="Dry-run route + simulated ArUco camera event (no MAVLink connection or flight commands)",
    )
    simulated_mission.add_argument("--route", default=None, help="Override waypoint JSON file")
    simulated_mission.add_argument(
        "--frame-interval", type=float, default=0.5,
        help="Delay between simulated camera frames in seconds (default: 0.5)",
    )

    mission = sub.add_parser("mission", help="Preview or run the Guided waypoint route")
    mission.add_argument("--execute", action="store_true", help="Send flight commands to SITL")
    mission.add_argument("--route", default=None, help="Override waypoint JSON file")
    mission.add_argument("--no-rtl", action="store_true", help="Do not request RTL after route")
    vision_group = mission.add_mutually_exclusive_group()
    vision_group.add_argument(
        "--watch-camera", action="store_true",
        help="Monitor a physical camera during route; on marker detection, pause in LOITER",
    )
    vision_group.add_argument(
        "--watch-simulated-camera", action="store_true",
        help="Use a synthetic 3-frame ArUco sequence during SITL route testing (no webcam required)",
    )
    mission.add_argument(
        "--simulated-frame-interval", type=float, default=1.5,
        help="Seconds per synthetic frame when --watch-simulated-camera is used (default: 1.5)",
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
        if args.watch_camera or args.watch_simulated_camera:
            print("[INFO] Camera monitoring starts only with --execute.")
        return 0

    if args.simulated_frame_interval < 0:
        raise ValueError("--simulated-frame-interval must be zero or greater")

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
        elif args.watch_simulated_camera:
            print(
                "[VISION] Synthetic camera enabled: the marker event is time-based "
                "and is not linked to the simulated vehicle's geographic position."
            )
            source = SimulatedCamera.demo(
                frame_interval_sec=args.simulated_frame_interval,
                loop=False,
            )
            marker_monitor = MarkerMonitor(
                settings.camera_index,
                settings.marker_id,
                settings.aruco_dictionary,
                camera_source=source,
            )
            marker_monitor.start()
        runner = MissionRunner(client, settings.telemetry_timeout_sec)
        completed = runner.run_guided_waypoints(
            waypoints,
            return_home=not args.no_rtl,
            marker_monitor=marker_monitor,
        )
        if not completed:
            print(
                "[MISSION] Route stopped by the vision monitor. "
                "Confirm LOITER in Mission Planner; no automatic landing was attempted."
            )
    finally:
        if marker_monitor is not None:
            marker_monitor.stop()
        client.close()
    return 0



def command_simulate_mission(settings: Settings, args: argparse.Namespace) -> int:
    """Dry-run the mission/marker event pipeline without connecting to SITL."""
    route_path = Path(args.route) if args.route else settings.waypoint_file
    waypoints = load_waypoints(route_path, settings.waypoint_acceptance_radius_m)
    if args.frame_interval < 0:
        raise ValueError("--frame-interval must be zero or greater")

    print(f"[SIM MISSION] Loaded {len(waypoints)} waypoint(s) from {route_path}")
    print("[SIM MISSION] DRY RUN: no MAVLink connection and no flight commands.")

    source = SimulatedCamera.demo(
        frame_interval_sec=args.frame_interval,
        loop=False,
    )
    monitor = MarkerMonitor(
        settings.camera_index,
        settings.marker_id,
        settings.aruco_dictionary,
        camera_source=source,
    )

    try:
        monitor.start()
        # A simulated route step must be slower than the camera frame stream.
        # The demo sequence has three frames; allowing roughly two frame intervals
        # between previewed waypoints gives the monitor time to process the blank
        # frame and the non-target marker before the target appears. This makes
        # the pause deterministic for the default three-frame demo rather than
        # printing all waypoints before the asynchronous detector fires.
        route_step_wait_sec = max(0.1, 2 * args.frame_interval + 0.2)

        for index, waypoint in enumerate(waypoints, start=1):
            print(
                f"[SIM MISSION] Preview waypoint {index}/{len(waypoints)}: "
                f"lat={waypoint.latitude:.7f}, lon={waypoint.longitude:.7f}, "
                f"alt={waypoint.altitude_m:.1f}m"
            )
            # Wait for the marker monitor while simulating route progress.
            if monitor.detected.wait(timeout=route_step_wait_sec):
                print("[SIM MISSION] Target marker event received; route preview paused.")
                print(
                    "[SIM MISSION] In a real SITL mission, the route handler would "
                    "request LOITER here. This dry-run sends no MAVLink commands."
                )
                print(
                    "[LANDING] Automatic landing remains blocked: image-only "
                    "candidate patches are not verified safe landing sites."
                )
                return 0
            if monitor.failed.is_set():
                print("[SIM MISSION ERROR] Simulated camera monitor failed.")
                return 1
            if monitor.finished.is_set():
                break

        # The target frame may arrive just after the last waypoint preview tick.
        if monitor.detected.wait(timeout=route_step_wait_sec):
            print("[SIM MISSION] Target marker event received; route preview paused.")
            print("[SIM MISSION] No MAVLink connection and no flight commands were used.")
            print("[LANDING] Automatic landing remains blocked pending independent safety evidence.")
        elif monitor.failed.is_set():
            print("[SIM MISSION ERROR] Simulated camera monitor failed.")
            return 1
        else:
            print("[SIM MISSION] Route preview ended; no target marker event received.")
        return 0
    finally:
        monitor.stop()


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
        if args.command == "simulate-mission":
            return command_simulate_mission(settings, args)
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
