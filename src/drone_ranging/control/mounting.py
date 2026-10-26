"""Camera-to-body mounting transform (plan job F01 software side).

Body frame follows the Crazyflie convention: +x forward, +y left, +z up. Camera frame
is +x image-right, +y image-down, +z optical axis. A mount must be measured and
marked verified on hardware before it may produce motion commands.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..jsonio import read_json

AXIS_TOLERANCE_DEG = 5.0


@dataclass(frozen=True)
class CameraMount:
    body_from_camera: tuple[tuple[float, float, float], ...]
    verified: bool
    provenance: str

    def __post_init__(self) -> None:
        matrix = np.asarray(self.body_from_camera, np.float64)
        if matrix.shape != (3, 3) or not np.isfinite(matrix).all():
            raise ValueError("body_from_camera must be a finite 3x3 matrix")
        if not np.allclose(matrix @ matrix.T, np.eye(3), atol=1e-6) or np.linalg.det(matrix) < 0:
            raise ValueError("body_from_camera must be a proper rotation")
        if type(self.verified) is not bool:
            raise ValueError("verified must be a boolean")
        if not isinstance(self.provenance, str) or not self.provenance.strip():
            raise ValueError("Mount provenance is required")
        object.__setattr__(self, "body_from_camera", tuple(tuple(map(float, r)) for r in matrix))

    @property
    def matrix(self) -> np.ndarray:
        return np.asarray(self.body_from_camera, np.float64)

    def control_axis(self) -> tuple[int, float]:
        """Return (body axis index, sign) aligned with the optical axis.

        Raises ValueError unless the optical axis lies within tolerance of a single
        horizontal body axis, as required for one-axis fixed-heading control.
        """
        optical = self.matrix[:, 2]
        axis = int(np.argmax(np.abs(optical)))
        angle = np.degrees(np.arccos(np.clip(abs(optical[axis]), -1.0, 1.0)))
        if axis == 2 or angle > AXIS_TOLERANCE_DEG:
            raise ValueError("Optical axis is not aligned with a horizontal body axis")
        return axis, float(np.sign(optical[axis]))

    def body_velocity(self, toward_target_mps: float) -> tuple[float, float, float]:
        if not self.verified:
            raise ValueError("Camera mount is not verified on hardware (F01)")
        axis, sign = self.control_axis()
        velocity = [0.0, 0.0, 0.0]
        velocity[axis] = sign * float(toward_target_mps)
        return tuple(velocity)

    @classmethod
    def load(cls, path) -> CameraMount:
        return cls(**read_json(path))


NOMINAL_FORWARD = ((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0))
