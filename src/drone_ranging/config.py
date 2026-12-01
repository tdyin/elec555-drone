from __future__ import annotations

from dataclasses import asdict, dataclass, replace
from pathlib import Path

import numpy as np

from .jsonio import identity, read_json


def _positive(value: float, name: str) -> None:
    if isinstance(value, bool) or not np.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be finite and positive")


def _integer(value: int, name: str, minimum: int = 0) -> None:
    if type(value) is not int or value < minimum:
        raise ValueError(f"{name} must be an integer >= {minimum}")


@dataclass(frozen=True)
class Calibration:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    distortion: tuple[float, ...]
    provenance: str
    schema_version: int = 1

    def __post_init__(self) -> None:
        if self.schema_version != 1:
            raise ValueError("Unsupported calibration schema")
        _integer(self.width, "width", 1)
        _integer(self.height, "height", 1)
        _positive(self.fx, "fx")
        _positive(self.fy, "fy")
        if not np.isfinite([self.cx, self.cy]).all():
            raise ValueError("Principal point must be finite")
        object.__setattr__(self, "distortion", tuple(self.distortion))
        if len(self.distortion) not in (4, 5, 8, 12, 14):
            raise ValueError("Use 4, 5, 8, 12, or 14 OpenCV distortion coefficients")
        if not np.isfinite(self.distortion).all():
            raise ValueError("Distortion must be finite")
        if not isinstance(self.provenance, str) or not self.provenance.strip():
            raise ValueError("Calibration provenance is required")

    @property
    def matrix(self) -> np.ndarray:
        return np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1.0]])

    @property
    def coefficients(self) -> np.ndarray:
        return np.array(self.distortion, dtype=np.float64)

    @property
    def config_id(self) -> str:
        return identity(asdict(self))

    def scaled(self, width: int, height: int) -> Calibration:
        """Pure resize using OpenCV pixel-center convention; no crop/rotation."""
        _integer(width, "width", 1)
        _integer(height, "height", 1)
        sx, sy = width / self.width, height / self.height
        return replace(self, width=width, height=height, fx=self.fx * sx,
                       fy=self.fy * sy, cx=(self.cx + 0.5) * sx - 0.5,
                       cy=(self.cy + 0.5) * sy - 0.5,
                       provenance=f"Resized from {self.config_id}: {self.provenance}")

    @classmethod
    def load(cls, path: str | Path) -> Calibration:
        return cls(**read_json(path))


@dataclass(frozen=True)
class RangingConfig:
    tag_id: int = 0
    tag_size_m: float = 0.10
    family: str = "tag36h11"
    min_edge_px: float = 16.0
    border_margin_px: float = 2.0
    max_reprojection_rms_px: float = 2.0
    ambiguity_error_gap_px: float = 0.25
    ambiguity_angle_deg: float = 5.0
    # Orientation-only ambiguity: accept when every plausible candidate's position agrees
    # with the best one within this fraction of depth (position is all ranging/control use).
    # 0 = reject any orientation ambiguity.
    ambiguity_position_tolerance: float = 0.0
    min_depth_m: float = 0.1
    max_depth_m: float = 3.0
    max_hamming: int = 0
    quad_decimate: float = 1.0
    schema_version: int = 1

    def __post_init__(self) -> None:
        if self.schema_version != 1 or self.family != "tag36h11":
            raise ValueError("Only schema 1 and tag36h11 are supported")
        _integer(self.tag_id, "tag_id")
        if self.tag_id >= 587:
            raise ValueError("tag36h11 ID must be < 587")
        _integer(self.max_hamming, "max_hamming")
        if self.max_hamming > 2:
            raise ValueError("AprilTag supports at most 2 corrected bits")
        for name in ("tag_size_m", "min_edge_px", "max_reprojection_rms_px",
                     "ambiguity_error_gap_px", "ambiguity_angle_deg",
                     "min_depth_m", "max_depth_m", "quad_decimate"):
            _positive(getattr(self, name), name)
        if not np.isfinite(self.border_margin_px) or self.border_margin_px < 0:
            raise ValueError("border_margin_px must be finite and nonnegative")
        if self.min_depth_m >= self.max_depth_m:
            raise ValueError("min_depth_m must be less than max_depth_m")
        if (isinstance(self.ambiguity_position_tolerance, bool)
                or not np.isfinite(self.ambiguity_position_tolerance)
                or not 0 <= self.ambiguity_position_tolerance <= 0.05):
            raise ValueError("ambiguity_position_tolerance must be in [0, 0.05]")
        if self.ambiguity_angle_deg > 180:
            raise ValueError("ambiguity_angle_deg must be <= 180")

    @property
    def config_id(self) -> str:
        return identity(asdict(self))

    @classmethod
    def load(cls, path: str | Path) -> RangingConfig:
        return cls(**read_json(path))
