"""Deterministic pinhole images for integration tests, not hardware evidence."""
from __future__ import annotations

from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np

from .acquisition.recording import FrameMetadata, RecordingWriter
from .config import Calibration, RangingConfig
from .jsonio import write_json
from .perception.geometry import object_corners


def front_facing_rotation(yaw_deg: float = 0, roll_deg: float = 0) -> np.ndarray:
    yaw, roll = np.radians([yaw_deg, roll_deg])
    ry = np.array([[np.cos(yaw), 0, np.sin(yaw)], [0, 1, 0],
                   [-np.sin(yaw), 0, np.cos(yaw)]])
    rz = np.array([[np.cos(roll), -np.sin(roll), 0],
                   [np.sin(roll), np.cos(roll), 0], [0, 0, 1]])
    return cv2.Rodrigues(rz @ ry @ np.diag([1.0, -1.0, -1.0]))[0].reshape(3)


def render_tag(calibration: Calibration, config: RangingConfig,
               translation: tuple[float, float, float], *, yaw_deg: float = 0,
               roll_deg: float = 0, tag_id: int | None = None) -> np.ndarray:
    if np.any(calibration.coefficients != 0):
        raise ValueError("Synthetic raster renderer supports zero distortion only")
    if translation[2] <= 0:
        raise ValueError("Synthetic target must be in front of camera")
    scale = 4
    high = calibration.scaled(calibration.width * scale, calibration.height * scale)
    rvec = front_facing_rotation(yaw_deg, roll_deg)
    pixels, _ = cv2.projectPoints(object_corners(config.tag_size_m), rvec,
                                  np.array(translation, np.float64), high.matrix,
                                  high.coefficients)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    marker = cv2.aruco.generateImageMarker(dictionary, config.tag_id if tag_id is None else tag_id, 160)
    # OpenCV's bitmap orientation differs by 180 degrees from our AprilTag corner frame.
    marker = np.ascontiguousarray(np.rot90(marker, 2))
    source = np.array([[-0.5, -0.5], [159.5, -0.5], [159.5, 159.5], [-0.5, 159.5]], np.float32)
    transform = cv2.getPerspectiveTransform(source, pixels.reshape(4, 2).astype(np.float32))
    image = cv2.warpPerspective(marker, transform, (high.width, high.height),
                                flags=cv2.INTER_NEAREST, borderValue=255)
    return cv2.resize(image, (calibration.width, calibration.height), interpolation=cv2.INTER_AREA)


def create_demo(directory: str | Path, frames: int = 300) -> Path:
    if type(frames) is not int or frames < 6:
        raise ValueError("Demo needs at least six frames")
    root = Path(directory)
    root.mkdir(parents=True, exist_ok=False)
    calibration = Calibration(320, 320, 250, 250, 159.5, 159.5, (0, 0, 0, 0, 0),
                              "SYNTHETIC DEMO ONLY; not AI-deck calibration")
    config = RangingConfig()
    write_json(root / "calibration.json", asdict(calibration))
    write_json(root / "ranging.json", asdict(config))
    scenarios = [("front_0.5", (0.0, 0.0, 0.5), 0, 0),
                 ("front_0.75", (0.0, 0.0, 0.75), 0, 0),
                 ("offcenter_1.0", (0.12, 0.03, 1.0), 0, 0),
                 ("yaw30_0.6", (0.0, 0.0, 0.6), 30, 0),
                 ("no_tag", None, 0, 0),
                 ("wrong_id", (0.0, 0.0, 0.5), 0, 1)]
    rendered = [np.full((320, 320), 255, np.uint8) if t is None else
                render_tag(calibration, config, t, yaw_deg=yaw, tag_id=tag)
                for _, t, yaw, tag in scenarios]
    with RecordingWriter(root / "recording", {"kind": "synthetic", "seed": 0,
                         "description": "Six rendered scenarios; repeated frames are not independent trials"}) as writer:
        for i in range(frames):
            case = min(i * len(scenarios) // frames, len(scenarios) - 1)
            name, translation, _, _ = scenarios[case]
            metadata = FrameMetadata(
                frame_id=i, source_frame_id=i,
                capture_timestamp_ns=i * 50_000_000,
                receive_timestamp_ns=i * 50_000_000 + 10_000_000,
                capture_clock="synthetic", receive_clock="synthetic", clock_uncertainty_ns=0,
                source_encoding="synthetic-gray8", camera_settings={"renderer": "pinhole-4x"},
                placement_id=name,
                reference_depth_m=translation[2] if translation is not None else None,
            )
            writer.append(rendered[case], metadata)
    return root
