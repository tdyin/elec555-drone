from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Protocol

import cv2
import numpy as np

from ..acquisition.recording import Frame, validate_image
from ..config import Calibration, RangingConfig
from .detector import AprilTagDetector, Detection
from .geometry import normal_angle_deg, solve_poses, width_depth


class DetectorProtocol(Protocol):
    def detect(self, image: np.ndarray) -> list[Detection]: ...


@dataclass(frozen=True)
class Estimate:
    valid: bool
    reason: str
    detected_ids: list[int]
    tag_id: int | None = None
    hamming: int | None = None
    decision_margin: float | None = None
    corners_px: list[list[float]] | None = None
    depth_m: float | None = None
    range_m: float | None = None
    width_depth_m: float | None = None
    translation_m: list[float] | None = None
    rotation_vector_rad: list[float] | None = None
    reprojection_rms_px: float | None = None
    candidate_count: int = 0


class RangingPipeline:
    def __init__(self, calibration: Calibration, config: RangingConfig,
                 detector: DetectorProtocol | None = None):
        self.calibration, self.config = calibration, config
        self.detector = detector if detector is not None else AprilTagDetector(config)

    def estimate(self, image: np.ndarray) -> Estimate:
        validate_image(image)
        c, config = self.calibration, self.config
        if image.shape != (c.height, c.width):
            return Estimate(False, "calibration_size_mismatch", [])
        detections = self.detector.detect(image)
        ids = sorted(d.tag_id for d in detections)
        matches = [d for d in detections if d.tag_id == config.tag_id]
        if not matches:
            return Estimate(False, "wrong_id" if detections else "no_tag", ids)
        if len(matches) != 1:
            return Estimate(False, "duplicate_target", ids, tag_id=config.tag_id)
        detection = matches[0]
        corners = np.asarray(detection.corners, np.float64)
        base = {"detected_ids": ids, "tag_id": config.tag_id,
                "hamming": detection.hamming,
                "decision_margin": float(detection.decision_margin)
                if np.isfinite(detection.decision_margin) else None}
        if corners.shape != (4, 2) or not np.isfinite(corners).all():
            return Estimate(False, "invalid_corners", **base)
        base["corners_px"] = corners.tolist()
        if detection.hamming > config.max_hamming:
            return Estimate(False, "corrected_bits", **base)
        margin = config.border_margin_px
        if (np.any(corners < margin) or np.any(corners[:, 0] > c.width - 1 - margin)
                or np.any(corners[:, 1] > c.height - 1 - margin)):
            return Estimate(False, "clipped_target", **base)
        if not cv2.isContourConvex(corners.astype(np.float32)):
            return Estimate(False, "invalid_corners", **base)
        edges = np.linalg.norm(corners - np.roll(corners, -1, axis=0), axis=1)
        if min(edges) < config.min_edge_px:
            return Estimate(False, "small_footprint", **base)
        try:
            poses = solve_poses(corners, c, config.tag_size_m)
        except cv2.error:
            return Estimate(False, "pose_solver_failed", **base)
        base["candidate_count"] = len(poses)
        if not poses:
            return Estimate(False, "no_positive_finite_pose", **base)
        best = poses[0]
        base["reprojection_rms_px"] = best.rms_px
        if best.rms_px > config.max_reprojection_rms_px:
            return Estimate(False, "poor_reprojection", **base)
        orientation_ambiguous = False
        for alternative in poses[1:]:
            if (alternative.rms_px <= config.max_reprojection_rms_px
                and alternative.rms_px - best.rms_px < config.ambiguity_error_gap_px
                and normal_angle_deg(best, alternative) > config.ambiguity_angle_deg):
                spread = np.linalg.norm(alternative.translation - best.translation)
                tolerance = config.ambiguity_position_tolerance * float(best.translation[2])
                if config.ambiguity_position_tolerance == 0 or spread > tolerance:
                    return Estimate(False, "ambiguous_pose", **base)
                orientation_ambiguous = True
        depth = float(best.translation[2])
        if not config.min_depth_m <= depth <= config.max_depth_m:
            return Estimate(False, "outside_depth_limits", **base)
        return Estimate(True, "valid_orientation_ambiguous" if orientation_ambiguous else "valid",
                        **base, depth_m=depth,
                        range_m=float(np.linalg.norm(best.translation)),
                        width_depth_m=width_depth(corners, c, config.tag_size_m),
                        translation_m=best.translation.tolist(),
                        rotation_vector_rad=best.rotation_vector.tolist())

    def process(self, frame: Frame) -> dict:
        # Replay deliberately does not compare historical timestamps to today's clock.
        return {"schema_version": 1, "mode": "offline_replay", "control_eligible": False,
                "calibration_id": self.calibration.config_id,
                "config_id": self.config.config_id,
                "width": frame.image.shape[1], "height": frame.image.shape[0],
                "metadata": asdict(frame.metadata),
                "estimate": asdict(self.estimate(frame.image))}


def overlay(image: np.ndarray, estimate: dict) -> np.ndarray:
    result = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    color = (0, 180, 0) if estimate["valid"] else (0, 0, 220)
    if estimate["corners_px"] is not None:
        corners = np.rint(estimate["corners_px"]).astype(np.int32)
        cv2.polylines(result, [corners], True, color, 1, cv2.LINE_AA)
        for index, point in enumerate(corners):
            cv2.putText(result, str(index), tuple(point), cv2.FONT_HERSHEY_SIMPLEX,
                        0.35, (255, 0, 0), 1, cv2.LINE_AA)
    text = (f"Z={estimate['depth_m']:.3f}m R={estimate['range_m']:.3f}m"
            if estimate["valid"] else estimate["reason"])
    cv2.putText(result, text, (4, 16), cv2.FONT_HERSHEY_SIMPLEX,
                0.4, color, 1, cv2.LINE_AA)
    return result
