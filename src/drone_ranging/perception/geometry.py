from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from ..config import Calibration


def object_corners(size_m: float) -> np.ndarray:
    """IPPE_SQUARE order; tag x right, y up, z out of printed face."""
    h = size_m / 2
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)


@dataclass(frozen=True)
class Pose:
    rotation_vector: np.ndarray
    translation: np.ndarray
    rms_px: float

    @property
    def normal(self) -> np.ndarray:
        return cv2.Rodrigues(self.rotation_vector)[0][:, 2]


def solve_poses(corners: np.ndarray, calibration: Calibration, size_m: float) -> list[Pose]:
    """Use raw distorted pixels; OpenCV corrects distortion exactly once."""
    points = object_corners(size_m)
    # IPPE's rotation conversion is unstable at an exact half-turn (OpenCV 4.12).
    # Solve in a y-down/z-in frame, cyclically starting at the screen's bottom-left
    # corner to keep in-plane rotation near zero. Restore the coded tag frame below;
    # this is a correspondence-preserving basis change, not arbitrary corner sorting.
    solver_corners = np.asarray(corners, np.float64)[[3, 2, 1, 0]]
    shift = int(np.argmin(solver_corners[:, 0] - solver_corners[:, 1]))
    solver_corners = np.roll(solver_corners, -shift, axis=0)
    angle = shift * np.pi / 2
    restore = np.array([[np.cos(angle), -np.sin(angle), 0],
                        [np.sin(angle), np.cos(angle), 0], [0, 0, 1]]) @ np.diag([1., -1., -1.])
    _, rvecs, tvecs, _ = cv2.solvePnPGeneric(
        points, np.ascontiguousarray(solver_corners), calibration.matrix,
        calibration.coefficients, flags=cv2.SOLVEPNP_IPPE_SQUARE,
    )
    poses = []
    for rvec, tvec in zip(rvecs, tvecs):
        rvec, tvec = rvec.reshape(3), tvec.reshape(3)
        if not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
            continue
        rvec = cv2.Rodrigues(cv2.Rodrigues(rvec)[0] @ restore)[0].reshape(3)
        camera_points = points @ cv2.Rodrigues(rvec)[0].T + tvec
        if np.any(camera_points[:, 2] <= 0):
            continue
        projected, _ = cv2.projectPoints(points, rvec, tvec, calibration.matrix,
                                         calibration.coefficients)
        rms = float(np.sqrt(np.mean(np.sum((projected.reshape(4, 2) - corners) ** 2, axis=1))))
        if np.isfinite(rms):
            poses.append(Pose(rvec, tvec, rms))
    return sorted(poses, key=lambda pose: pose.rms_px)


def normal_angle_deg(first: Pose, second: Pose) -> float:
    return float(np.degrees(np.arccos(np.clip(first.normal @ second.normal, -1.0, 1.0))))


def width_depth(corners: np.ndarray, calibration: Calibration, size_m: float) -> float | None:
    corrected = cv2.undistortPoints(corners.reshape(4, 1, 2), calibration.matrix,
                                    calibration.coefficients, P=calibration.matrix).reshape(4, 2)
    width = (abs(corrected[1, 0] - corrected[0, 0]) +
             abs(corrected[2, 0] - corrected[3, 0])) / 2
    if not np.isfinite(width) or width < 1e-6:
        return None
    return float(calibration.fx * size_m / width)
