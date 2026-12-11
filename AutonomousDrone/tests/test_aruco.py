import cv2

from drone_app.vision.aruco_detector import ArucoDetector


def test_detects_generated_target_marker():
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    marker = cv2.aruco.generateImageMarker(dictionary, 25, 300)
    frame = cv2.copyMakeBorder(marker, 60, 60, 60, 60, cv2.BORDER_CONSTANT, value=255)
    frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)

    detections = ArucoDetector(marker_id=25).detect(frame)

    assert len(detections) == 1
    assert detections[0].marker_id == 25
    assert detections[0].area_px > 0
