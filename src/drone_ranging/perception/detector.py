from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from pupil_apriltags import Detector

from ..acquisition.recording import validate_image
from ..config import RangingConfig


@dataclass(frozen=True)
class Detection:
    tag_id: int
    # Tag-relative TL, TR, BR, BL; preserve coded orientation, not screen ordering.
    corners: np.ndarray
    hamming: int = 0
    decision_margin: float = 0.0


class AprilTagDetector:
    def __init__(self, config: RangingConfig):
        self._detector = Detector(families=config.family, nthreads=1,
                                  quad_decimate=config.quad_decimate,
                                  quad_sigma=0.0, refine_edges=1,
                                  decode_sharpening=0.25, debug=0)

    def detect(self, image: np.ndarray) -> list[Detection]:
        validate_image(image)
        found = self._detector.detect(np.ascontiguousarray(image), estimate_tag_pose=False)
        # AprilTag native corners: LB, RB, RT, LT. IPPE mapping: LT, RT, RB, LB.
        return [Detection(int(d.tag_id), np.asarray(d.corners[[3, 2, 1, 0]], np.float64),
                          int(d.hamming), float(d.decision_margin)) for d in found]
