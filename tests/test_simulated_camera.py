from drone_app.vision.aruco_detector import ArucoDetector
from drone_app.vision.monitor import MarkerMonitor
from drone_app.vision.simulated_camera import EndOfFrameSequence, SimulatedCamera


def test_simulated_camera_demo_sequence_detects_only_target_marker():
    camera = SimulatedCamera.demo(frame_interval_sec=0, loop=False)
    detector = ArucoDetector(marker_id=25, dictionary_name="DICT_4X4_50")
    results = []

    with camera:
        for _ in range(3):
            results.append(detector.detect(camera.read()))
        try:
            camera.read()
        except EndOfFrameSequence:
            pass
        else:
            raise AssertionError("Expected the finite frame sequence to end")

    assert results[0] == []
    assert results[1] == []
    assert len(results[2]) == 1
    assert results[2][0].marker_id == 25


def test_marker_monitor_accepts_simulated_camera_source():
    camera = SimulatedCamera.demo(frame_interval_sec=0, loop=False)
    monitor = MarkerMonitor(
        camera_index=0,
        marker_id=25,
        dictionary_name="DICT_4X4_50",
        camera_source=camera,
    )

    try:
        monitor.start()
        assert monitor.detected.wait(timeout=3.0)
        assert monitor.detection is not None
        assert monitor.detection.marker_id == 25
    finally:
        monitor.stop()
