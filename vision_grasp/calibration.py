"""Map a synthetic overhead ArUco observation to a metric plane, with rejection."""

from dataclasses import dataclass
from math import dist

import cv2
import numpy as np

from .core import dictionary, inverse

# The calibration fixture and the tags are represented on one measurement plane.
LANDMARKS = {
    30: (0.04, -0.205),
    31: (0.24, -0.205),
    32: (0.44, -0.205),
    33: (0.44, 0.0),
    34: (0.44, 0.205),
    35: (0.24, 0.205),
    36: (0.04, 0.205),
    37: (0.04, 0.0),
}
PARCEL, DESTINATION = 7, 8
NOMINAL = np.array([[1500.0, 0.0, 40.0], [0.0, -1500.0, 380.0], [0.0, 0.0, 1.0]])
FIXED = np.linalg.inv(NOMINAL)
MAX_AGE = 0.150
REFERENCE_ERROR = 0.0015
MAX_RELEASE_ERROR = 0.00165


class Reject(Exception):
    """Observation fails an acceptance check."""


@dataclass(frozen=True)
class Frame:
    mono: np.ndarray
    timestamp: float
    sequence: int


@dataclass(frozen=True)
class Observation:
    parcel: tuple
    goal: tuple | None
    landmarks: int
    residual_mm: float | None


def warp(h, points):
    return cv2.perspectiveTransform(np.asarray(points, dtype=float).reshape(-1, 1, 2), h)[:, 0, :]


def detect(image):
    if image.ndim != 2 or image.dtype != np.uint8:
        raise Reject("invalid_image")
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    corners, ids, _ = cv2.aruco.ArucoDetector(dictionary(), params).detectMarkers(image)
    marks = {}
    if ids is not None:
        for i, c in zip(ids.ravel(), corners):
            i = int(i)
            if i in marks:
                raise Reject("duplicate_tag")
            marks[i] = c.reshape(4, 2).mean(axis=0).astype(float)
    return marks


def calibrate(marks):
    keys = sorted(LANDMARKS.keys() & marks.keys())
    if len(keys) < 5:
        raise Reject("insufficient_anchors")
    uv = np.array([marks[k] for k in keys])
    xy = np.array([LANDMARKS[k] for k in keys])
    h, mask = cv2.findHomography(
        uv, xy, cv2.RANSAC, REFERENCE_ERROR, maxIters=500, confidence=0.999
    )
    if h is None or mask is None or not np.isfinite(h).all():
        raise Reject("degenerate_calibration")
    good = mask.ravel().astype(bool)
    points = xy[good]
    if (
        good.sum() < max(5, len(keys) - 1)
        or cv2.contourArea(cv2.convexHull(points.astype("f"))) < 0.085
    ):
        raise Reject("poor_anchor_coverage")
    # Only use a well supported planar map. Check local scale and orientation.
    residual = np.linalg.norm(warp(h, uv[good]) - points, axis=1)
    p, x, y = warp(h, [(400.0, 380.0), (500.0, 380.0), (400.0, 480.0)])
    basis = np.array([x - p, y - p])
    singular = np.linalg.svd(basis, compute_uv=False)
    if (
        np.linalg.det(basis) >= 0
        or min(singular) < 0.045
        or max(singular) > 0.09
        or residual.max() > REFERENCE_ERROR
    ):
        raise Reject("calibration_residual")
    return h, int(good.sum()), round(float(residual.max() * 1000), 4)


def inspect(frame, now, after, *, online, before):
    if frame.sequence <= after or not 0 <= now - frame.timestamp <= MAX_AGE:
        raise Reject("stale_frame")
    marks = detect(frame.mono)
    if PARCEL not in marks or (before and DESTINATION not in marks):
        raise Reject("missing_tag")
    if online:
        h, n, err = calibrate(marks)
    else:
        h, n, err = FIXED, 0, None
    pick = tuple(warp(h, [marks[PARCEL]])[0].tolist())
    goal = tuple(warp(h, [marks[DESTINATION]])[0].tolist()) if before else None
    if not np.isfinite(pick).all() or (before and not np.isfinite(goal).all()):
        raise Reject("nonfinite")
    if before:
        if any(inverse(*xy) is None for xy in [pick, goal]):
            raise Reject("unreachable")
        if not (
            0.07 <= pick[0] <= 0.405
            and -0.18 <= pick[1] <= -0.045
            and 0.07 <= goal[0] <= 0.405
            and 0.045 <= goal[1] <= 0.18
            and dist(pick, goal) > 0.10
        ):
            raise Reject("outside_workcell")
    return Observation(pick, goal, n, err)
