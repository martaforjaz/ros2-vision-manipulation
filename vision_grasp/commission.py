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


def image(scene, parcel, before, attempt, *, illumination=1.0, exposure=1.0, projection=NOMINAL):
    """2D camera fixture independent of the estimator. All frames are monochrome."""
    rng = np.random.default_rng([scene.seed, int(before), attempt, 567])
    case = scene.case
    raw = np.full(SHAPE[::-1], 238, np.uint8)

    def tag(i, p, size):
        u, v = warp(projection, [p])[0]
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
        # Capture gain precedes read noise. Increased exposure does not undo
        # optical blur. The same first frame is used by all policies.
        frame = cv2.convertScaleAbs(frame, alpha=rng.uniform(0.38, 0.62) * illumination * exposure,
                                    beta=12.0)
        frame = cv2.GaussianBlur(frame, (7, 7), rng.uniform(1.05, 1.6))
    elif illumination != 1.0 or exposure != 1.0:
        frame = cv2.convertScaleAbs(frame, alpha=illumination * exposure)
    # Read noise for all scenes, including nominal.
    noise = rng.integers(-6, 7, size=frame.shape, dtype=np.int16)
    return np.clip(frame + noise, 0, 255).astype(np.uint8)


def run(scene, arm="stabilized", *, cell=None, frames=None, record=False,
        illumination=1.0, retake=False, adaptive=False, bias_xy=None, camera_log=None):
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

    if retake:
        result.update(retakes=0, exposure_s=0.0)

    def capture(before, xy, goal=None):
        nonlocal sequence, elapsed
        exposure = 1.0
        first = None
        for idx in range(2 if retake or arm in ("retry", "stabilized") else 1):
            elapsed += 0.04 * exposure
            if retake:
                result["exposure_s"] = round(result["exposure_s"] + 0.04 * exposure, 5)
            seq = sequence + 1
            stale = scene.case == "stale_stream" or (
                scene.case == "stale_first" and before and idx == 0
            )
            mono = image(scene, xy, before, idx, illumination=illumination, exposure=exposure)
            packet = Frame(mono, elapsed - (0.45 if stale else 0.015), seq)
            if frames is not None:
                frames.append(packet.mono)
            result["attempts"] += 1
            stage = "pick" if before else "verify"
            if retake and idx == 0:
                # Estimate the white background from sparse samples, not from
                # the fixture's light level. Bound the cost of a second frame.
                white = float(np.median(mono[::16, ::16]))
                exposure = min(4.0, max(1.0, 220.0 / max(white, 1)))
            try:
                obs = inspect(packet, elapsed, sequence, online=arm != "fixed", before=before)
                events.append(dict(stage=stage, sequence=seq, **asdict(obs)))
                if retake and idx == 0:
                    uncertain = white < 165 or (obs.residual_mm or 0) > 0.45
                    if not before:
                        uncertain |= abs(dist(obs.parcel, goal) - MAX_RELEASE_ERROR) < 0.00045
                    if uncertain:
                        first = obs
                        result["retakes"] += 1
                        continue
                if first is not None and (
                    dist(first.parcel, obs.parcel) > 0.001 or
                    (before and dist(first.goal, obs.goal) > 0.001)
                ):
                    raise Reject("unstable_observation")
                return obs
            except Reject as exc:
                events.append(dict(stage=stage, sequence=seq, rejected=str(exc)))
                weak_anchors = (retake and idx == 0 and white < 165
                                and str(exc) in ("insufficient_anchors", "poor_anchor_coverage"))
                if not weak_anchors and str(exc) not in ("missing_tag", "stale_frame"):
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
        if bias_xy is not None:
            # Simulator-only command perturbation. Keep both visual targets unchanged.
            drop = (drop[0] + bias_xy[0], drop[1] + bias_xy[1])
        motion = (cell or Cell()).transfer(
            scene.source,
            start.parcel,
            drop,
            fault=scene.case,
            record=record,
            stabilize=arm == "stabilized",
            adaptive=adaptive,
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
        if camera_log is not None:
            # Only for offline camera rendering, never read by either controller.
            camera_log.append(motion.final_xy)
        final = capture(False, motion.final_xy, start.goal)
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
