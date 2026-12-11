from pathlib import Path

import cv2


OUTPUT = Path("assets/test_aruco_25.png")
MARKER_ID = 25
DICTIONARY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def main() -> None:
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    if hasattr(cv2.aruco, "generateImageMarker"):
        image = cv2.aruco.generateImageMarker(DICTIONARY, MARKER_ID, 600)
    else:  # compatibility with older opencv-contrib builds
        image = cv2.aruco.drawMarker(DICTIONARY, MARKER_ID, 600)
    # Add a white quiet zone around the marker so detectors can find its outer border.
    image = cv2.copyMakeBorder(
        image, 100, 100, 100, 100,
        cv2.BORDER_CONSTANT,
        value=255,
    )
    cv2.imwrite(str(OUTPUT), image)
    print(f"Created {OUTPUT.resolve()}")


if __name__ == "__main__":
    main()
