"""Checkerboard intrinsics fitting with held-out validation (plan job B04).

Held-out reprojection error re-estimates each validation board pose with the fitted
intrinsics. It is a consistency check of the camera model, not an independent
accuracy measurement of ranging.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass

import cv2
import numpy as np

from .config import Calibration, _integer, _positive
from .jsonio import identity

GRID = 3
EDGE_RADIUS_FRACTION = 0.6


@dataclass(frozen=True)
class CheckerboardSpec:
    """Inner-corner counts and the measured (not nominal) square spacing."""
    columns: int
    rows: int
    square_size_m: float
    square_size_uncertainty_m: float | None = None

    def __post_init__(self) -> None:
        _integer(self.columns, "columns", 3)
        _integer(self.rows, "rows", 3)
        _positive(self.square_size_m, "square_size_m")
        if self.square_size_uncertainty_m is not None and (
                not np.isfinite(self.square_size_uncertainty_m) or self.square_size_uncertainty_m < 0):
            raise ValueError("square_size_uncertainty_m must be finite and nonnegative")

    @property
    def pattern(self) -> tuple[int, int]:
        return self.columns, self.rows

    def object_points(self) -> np.ndarray:
        grid = np.mgrid[0:self.columns, 0:self.rows].T.reshape(-1, 2)
        points = np.zeros((len(grid), 3), np.float32)
        points[:, :2] = grid * self.square_size_m
        return points


@dataclass(frozen=True)
class CalibrationView:
    view_id: int
    corners: np.ndarray  # (N, 2) raw image pixels in OpenCV row-major order
    sharpness: float | None = None


@dataclass(frozen=True)
class CalibrationResult:
    calibration: Calibration
    report: dict

    @property
    def accepted(self) -> bool:
        return bool(self.report["accepted"])


def sharpness(image: np.ndarray) -> float:
    """Variance of the Laplacian; recorded for inspection, not used as a gate."""
    return float(cv2.Laplacian(image, cv2.CV_64F).var())


def detect_checkerboard(image: np.ndarray, spec: CheckerboardSpec) -> np.ndarray | None:
    found, corners = cv2.findChessboardCornersSB(
        image, spec.pattern, flags=cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_ACCURACY)
    if not found or corners is None:
        return None
    corners = corners.reshape(-1, 2).astype(np.float64)
    if corners.shape[0] != spec.columns * spec.rows or not np.isfinite(corners).all():
        return None
    return corners


def split_validation(view_ids: list[int], every: int) -> list[int]:
    """Deterministically hold out every n-th view in sorted ID order."""
    _integer(every, "validation_every", 2)
    ordered = sorted(view_ids)
    return [view_id for index, view_id in enumerate(ordered) if index % every == every - 1]


def _rms(projected: np.ndarray, observed: np.ndarray) -> float:
    return float(np.sqrt(np.mean(np.sum((projected - observed) ** 2, axis=1))))


def _coverage(views: list[CalibrationView], width: int, height: int) -> list[list[int]]:
    counts = np.zeros((GRID, GRID), int)
    for view in views:
        cells = set()
        for u, v in view.corners:
            cells.add((min(int(v * GRID / height), GRID - 1), min(int(u * GRID / width), GRID - 1)))
        for cell in cells:
            counts[cell] += 1
    return counts.tolist()


def fit_calibration(views: list[CalibrationView], spec: CheckerboardSpec, width: int,
                    height: int, validation_ids: list[int], *, source: str,
                    min_training: int = 20, min_validation: int = 5,
                    max_validation_rms_px: float = 1.0) -> CalibrationResult:
    """Fit on training views only, then evaluate held-out views.

    Raises ValueError if the dataset cannot support a fit. A completed fit whose
    held-out target fails returns ``accepted: False``; callers must not deploy it.
    """
    _integer(width, "width", 2)
    _integer(height, "height", 2)
    _integer(min_training, "min_training", 3)
    _integer(min_validation, "min_validation", 1)
    _positive(max_validation_rms_px, "max_validation_rms_px")
    if not isinstance(source, str) or not source.strip():
        raise ValueError("Calibration source description is required")
    ids = [view.view_id for view in views]
    if len(set(ids)) != len(ids):
        raise ValueError("Duplicate calibration view IDs")
    unknown = set(validation_ids) - set(ids)
    if unknown:
        raise ValueError(f"Validation IDs not among detected views: {sorted(unknown)}")
    expected = spec.columns * spec.rows
    for view in views:
        if view.corners.shape != (expected, 2) or not np.isfinite(view.corners).all():
            raise ValueError(f"View {view.view_id} has malformed corners")
    held = set(validation_ids)
    training = [view for view in views if view.view_id not in held]
    validation = [view for view in views if view.view_id in held]
    if len(training) < min_training:
        raise ValueError(f"Need at least {min_training} training views; have {len(training)}")
    if len(validation) < min_validation:
        raise ValueError(f"Need at least {min_validation} held-out views; have {len(validation)}")

    objects = spec.object_points()
    rms, matrix, distortion, rvecs, tvecs = cv2.calibrateCamera(
        [objects] * len(training), [v.corners.astype(np.float32).reshape(-1, 1, 2) for v in training],
        (width, height), None, None)
    distortion = distortion.reshape(-1)
    if not np.isfinite(matrix).all() or not np.isfinite(distortion).all():
        raise ValueError("Calibration produced nonfinite parameters")

    training_errors = []
    for view, rvec, tvec in zip(training, rvecs, tvecs):
        projected, _ = cv2.projectPoints(objects, rvec, tvec, matrix, distortion)
        training_errors.append({"view_id": view.view_id, "sharpness": view.sharpness,
                                "rms_px": _rms(projected.reshape(-1, 2), view.corners)})

    center = np.array([(width - 1) / 2, (height - 1) / 2])
    half_diagonal = float(np.hypot(width, height) / 2)
    validation_errors, residuals, radii = [], [], []
    for view in validation:
        ok, rvec, tvec = cv2.solvePnP(objects, view.corners, matrix, distortion,
                                      flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            validation_errors.append({"view_id": view.view_id, "sharpness": view.sharpness,
                                      "rms_px": None, "pose_failed": True})
            continue
        projected = cv2.projectPoints(objects, rvec, tvec, matrix, distortion)[0].reshape(-1, 2)
        validation_errors.append({"view_id": view.view_id, "sharpness": view.sharpness,
                                  "rms_px": _rms(projected, view.corners), "pose_failed": False})
        residuals.append(np.linalg.norm(projected - view.corners, axis=1))
        radii.append(np.linalg.norm(view.corners - center, axis=1) / half_diagonal)

    failed = [e["view_id"] for e in validation_errors if e["pose_failed"]]
    if residuals:
        residual, radius = np.concatenate(residuals), np.concatenate(radii)
        overall = float(np.sqrt(np.mean(residual ** 2)))
        edge, inner = residual[radius >= EDGE_RADIUS_FRACTION], residual[radius < EDGE_RADIUS_FRACTION]
        regions = {name: {"corners": int(len(values)),
                          "rms_px": float(np.sqrt(np.mean(values ** 2))) if len(values) else None}
                   for name, values in (("center", inner), ("edge", edge))}
    else:
        overall, regions = None, {"center": {"corners": 0, "rms_px": None},
                                  "edge": {"corners": 0, "rms_px": None}}

    coverage = _coverage(training, width, height)
    warnings = []
    if any(count == 0 for row in coverage for count in row):
        warnings.append("Training corners do not cover every cell of a 3x3 image grid")
    if spec.square_size_uncertainty_m is None:
        warnings.append("Square spacing uncertainty was not recorded")
    accepted = overall is not None and not failed and overall <= max_validation_rms_px
    if not accepted:
        warnings.append("Held-out reprojection target not met; do not use this calibration")

    fx, fy, cx, cy = (float(matrix[0, 0]), float(matrix[1, 1]),
                      float(matrix[0, 2]), float(matrix[1, 2]))
    report = {
        "schema_version": 1, "job": "B04", "accepted": accepted, "source": source,
        "image_size": {"width": width, "height": height},
        "checkerboard": asdict(spec), "model": "opencv_pinhole_k1k2p1p2k3",
        "training_view_ids": [v.view_id for v in training],
        "validation_view_ids": [v.view_id for v in validation],
        "training_rms_px": float(rms), "training_views": training_errors,
        "validation_rms_px": overall, "validation_target_rms_px": max_validation_rms_px,
        "validation_views": validation_errors, "validation_pose_failures": failed,
        "validation_residual_regions": regions,
        "edge_region_definition": f"radius >= {EDGE_RADIUS_FRACTION} of half image diagonal",
        "training_coverage_3x3": coverage, "warnings": warnings,
        "note": "Held-out RMS re-fits each board pose; it checks model consistency, not ranging accuracy.",
    }
    status = "held-out target met" if accepted else "REJECTED: held-out target not met"
    held_out = "unavailable" if overall is None else f"{overall:.3f} px"
    calibration = Calibration(
        width, height, fx, fy, cx, cy, tuple(float(d) for d in distortion),
        f"Checkerboard fit ({status}); {spec.columns}x{spec.rows} inner corners, "
        f"square {spec.square_size_m} m; {len(training)} training / {len(validation)} held-out "
        f"views; held-out RMS {held_out}; source {source}; report {identity(report)}")
    return CalibrationResult(calibration, report)
