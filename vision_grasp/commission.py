"""One simulation-only warehouse transfer, from the first frame through verification."""

from dataclasses import asdict, dataclass
from math import dist
from time import perf_counter

import cv2
import numpy as np

from .calibration import (
    DESTINATION,
    LANDMARKS,
    MAX_RELEASE_ERROR,
    NOMINAL,
    PARCEL,
    Frame,
    Reject,
    inspect,
    warp,
)
from .contact import TOLERANCE, Cell
from .core import dictionary

SHAPE = (800, 760)
ARMS = ("fixed", "online", "retry", "stabilized")
NORMAL = ("nominal", "shift", "perspective", "outlier", "partial_view", "dim_blur")
RECOVERABLE = ("occluded_pick", "occluded_drop", "stale_first")
FAULTS = (
    "missing_parcel",
    "stale_stream",
    "duplicate_parcel",
    "missing_anchors",
    "unreachable",
    "grip_loss",
    "release_offset",
    "blind_after_place",
)
CASES = NORMAL + RECOVERABLE + FAULTS


@dataclass(frozen=True)
class Scene:
    seed: int
    case: str
    source: tuple
    destination: tuple
    homography: np.ndarray


def scenario(seed, case):
    if case not in CASES:
        raise ValueError("unknown case")
    rng = np.random.default_rng(seed)
    source = (float(rng.uniform(0.125, 0.355)), float(rng.uniform(-0.15, -0.075)))
    destination = (float(rng.uniform(0.125, 0.355)), float(rng.uniform(0.075, 0.15)))
    if case == "unreachable":
        destination = (0.47, 0.118)
    corners = np.array([[0, 0], [800, 0], [800, 760], [0, 760]], np.float32)
    moved = corners.copy()
    if case != "nominal":
        moved += rng.uniform(-12, 12, 2)
        if case != "shift":
            moved += rng.uniform(-17, 17, (4, 2))
    return Scene(seed, case, source, destination, cv2.getPerspectiveTransform(corners, moved))


def image(scene, parcel, before, attempt):
    """2D camera fixture independent of the estimator. All frames are monochrome."""
    rng = np.random.default_rng([scene.seed, int(before), attempt, 567])
    case = scene.case
    raw = np.full(SHAPE[::-1], 238, np.uint8)

    def tag(i, p, size):
        u, v = warp(NOMINAL, [p])[0]
        x, y = round(u - (size - 1) / 2), round(v - (size - 1) / 2)
        if x >= 0 and y >= 0 and x + size <= SHAPE[0] and y + size <= SHAPE[1]:
            raw[y : y + size, x : x + size] = cv2.aruco.generateImageMarker(dictionary(), i, size)

    for i, pt in LANDMARKS.items():
        if (case == "partial_view" and i in (30, 34)) or (case == "missing_anchors" and i > 32):
            continue
        if case == "outlier" and i == 31:
            pt = (pt[0] + 0.027, pt[1] + 0.014)
        tag(i, pt, 45)
    if before:
        tag(DESTINATION, scene.destination, 45)
    hide = (
        case == "missing_parcel"
        or (case == "occluded_pick" and before and attempt == 0)
        or (case == "occluded_drop" and not before and attempt == 0)
        or (case == "blind_after_place" and not before)
    )
    if not hide:
        tag(PARCEL, parcel, 41)
    if case == "duplicate_parcel":
        tag(PARCEL, (0.092, -0.024), 41)
    frame = cv2.warpPerspective(raw, scene.homography, SHAPE, borderValue=235)
    if case == "dim_blur":
        frame = cv2.convertScaleAbs(frame, alpha=rng.uniform(0.38, 0.62), beta=12.0)
        frame = cv2.GaussianBlur(frame, (7, 7), rng.uniform(1.05, 1.6))
    # Read noise for all scenes, including nominal.
    noise = rng.integers(-6, 7, size=frame.shape, dtype=np.int16)
    return np.clip(frame + noise, 0, 255).astype(np.uint8)


def run(scene, arm="stabilized", *, cell=None, frames=None, record=False):
    """The simulated plant and scorer alone access the true positions."""
    if arm not in ARMS:
        raise ValueError("unknown policy")
    t0 = perf_counter()
    elapsed = 0.0
    sequence = 0
    events = []
    result = {
        "seed": scene.seed,
        "case": scene.case,
        "arm": arm,
        "attempts": 0,
        "status": "pending",
        "moved": False,
        "lifted": False,
        "pick_error_mm": None,
        "drop_error_mm": None,
        "observed_error_mm": None,
        "contact_steps": 0,
        "forbidden_contacts": 0,
        "accepted": False,
        "correct": False,
        "false_accept": False,
        "motion_count": 0,
    }

    def capture(before, xy):
        nonlocal sequence, elapsed
        for idx in range(2 if arm in ("retry", "stabilized") else 1):
            elapsed += 0.04
            seq = sequence + 1
            stale = scene.case == "stale_stream" or (
                scene.case == "stale_first" and before and idx == 0
            )
            packet = Frame(image(scene, xy, before, idx), elapsed - (0.45 if stale else 0.015), seq)
            if frames is not None:
                frames.append(packet.mono)
            result["attempts"] += 1
            stage = "pick" if before else "verify"
            try:
                obs = inspect(packet, elapsed, sequence, online=arm != "fixed", before=before)
                events.append(dict(stage=stage, sequence=seq, **asdict(obs)))
                return obs
            except Reject as exc:
                events.append(dict(stage=stage, sequence=seq, rejected=str(exc)))
                if str(exc) not in ("missing_tag", "stale_frame"):
                    raise
                error = str(exc)
            finally:
                sequence = seq
        raise Reject(error)

    try:
        start = capture(True, scene.source)
        result["pick_error_mm"] = round(dist(start.parcel, scene.source) * 1000, 5)
        # Bias the actual lower/transfer setpoint in the placement fault.
        # Verification retains the unmodified destination.
        drop = start.goal
        if scene.case == "release_offset":
            drop = (drop[0] + 0.009, drop[1])
        motion = (cell or Cell()).transfer(
            scene.source,
            start.parcel,
            drop,
            fault=scene.case,
            record=record,
            stabilize=arm == "stabilized",
        )
        elapsed += motion.elapsed
        result.update(
            moved=True,
            motion_count=1,
            lifted=motion.peak_z > 0.09,
            contact_steps=motion.contact_steps,
            forbidden_contacts=motion.forbidden_contacts,
            drop_error_mm=round(1000 * dist(motion.final_xy, scene.destination), 5),
        )
        if record:
            result["trajectory"] = motion.trace
        if motion.status != "complete":
            raise Reject(motion.status)
        final = capture(False, motion.final_xy)
        delta = dist(final.parcel, start.goal)
        result["observed_error_mm"] = round(1000 * delta, 5)
        if delta > MAX_RELEASE_ERROR:
            raise Reject("placement_mismatch")
        result["status"] = "verified"
        result["accepted"] = True
        # Independent simulator scoring, never part of the control decision.
        result["correct"] = bool(
            dist(motion.final_xy, scene.destination) <= TOLERANCE
            and result["lifted"]
            and not motion.forbidden_contacts
        )
        result["false_accept"] = not result["correct"]
    except Reject as exc:
        result["status"] = str(exc)
    result["simulation_s"] = round(elapsed, 4)
    result["wall_ms"] = round(1000 * (perf_counter() - t0), 3)
    if record:
        result["observations"] = events
    return result
