"""Find the TV screen in a camera frame and warp it to a flat, front-on view."""
# BEGIN_CITATION [3]
import cv2
import numpy as np


def order_corners(points):
    """
    Order 4 points as top-left, top-right, bottom-left, bottom-right.

    Top-left has the smallest x + y and bottom-right the largest.
    Top-right has the smallest y - x and bottom-left the largest.
    """
    pts = np.asarray(points, dtype=np.float32).reshape(4, 2)
    total = pts.sum(axis=1)
    diff = pts[:, 1] - pts[:, 0]
    return np.float32([
        pts[np.argmin(total)],
        pts[np.argmin(diff)],
        pts[np.argmax(diff)],
        pts[np.argmax(total)],
    ])


class ScreenWarp:
    """
    Detect the TV screen once, then warp every frame with the saved transform.

    The perspective matrix is computed a single time in calibrate(), so warp()
    only runs cv2.warpPerspective on each frame.
    """

    def __init__(self, min_area=800000):
        """
        Create an uncalibrated screen warp.

        :param min_area: Minimum contour area in pixels for a quadrilateral to
            be accepted as the TV screen.
        """
        self.min_area = min_area
        self.matrix = None
        self.size = None
        self.screen = None

    @property
    def calibrated(self):
        """Whether the screen has been found and the matrix computed."""
        return self.matrix is not None

    def find_screen(self, frame):
        """
        Find the largest 4-sided contour in the frame.

        :returns: The quadrilateral as an OpenCV contour, or None if none found.
        """
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (11, 11), 0)
        edges = cv2.Canny(blurred, 50, 150)
        contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        for contour in sorted(contours, key=cv2.contourArea, reverse=True)[:10]:
            perimeter = cv2.arcLength(contour, True)
            approx = cv2.approxPolyDP(contour, 0.02 * perimeter, True)
            if len(approx) == 4:
                return approx
        return None

    def calibrate(self, screen, frame_shape):
        """
        Compute and save the perspective matrix for a detected screen.

        The output image has the same size as the camera frame.

        :param screen: Quadrilateral returned by find_screen().
        :param frame_shape: Shape of the camera frame, (height, width, ...).
        :returns: True if the screen was accepted and the matrix saved.
        """
        if screen is None or cv2.contourArea(screen) < self.min_area:
            return False
        corners = order_corners(screen)
        # A skewed contour can map two corners to the same point
        if len({tuple(c) for c in corners.tolist()}) != 4:
            return False
        height, width = frame_shape[:2]
        output = np.float32([[0, 0], [width, 0], [0, height], [width, height]])
        self.matrix = cv2.getPerspectiveTransform(corners, output)
        self.size = (width, height)
        self.screen = screen
        return True

    def warp(self, frame):
        """Warp a frame to the front-on screen view using the saved matrix."""
        return cv2.warpPerspective(frame, self.matrix, self.size, flags=cv2.INTER_LINEAR)
# END_CITATION
