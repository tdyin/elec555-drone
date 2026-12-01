from dataclasses import replace
import gc

import cv2
import numpy as np
import pytest

from drone_ranging.acquisition.recording import Frame, FrameMetadata
from drone_ranging.perception.detector import AprilTagDetector, Detection, release_detector
from drone_ranging.perception.geometry import Pose
from drone_ranging.perception.pipeline import RangingPipeline, overlay
from drone_ranging.synthetic import render_tag


class FixedDetector:
    def __init__(self, detections):
        self.detections = detections

    def detect(self, image):
        return self.detections


def square():
    return np.array([[130., 130.], [180., 130.], [180., 180.], [130., 180.]])


@pytest.mark.parametrize('roll', [0, 90, 180, 270])
def test_real_detector_preserves_tag_corner_order(calibration, config, roll):
    image = render_tag(calibration, config, (0, 0, .5), roll_deg=roll)
    detections = AprilTagDetector(config).detect(image)
    assert len(detections) == 1 and detections[0].tag_id == 0
    points = square() - [155, 155]
    angle = np.radians(roll)
    rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    expected = points @ rotation.T + [159.5, 159.5]
    np.testing.assert_allclose(detections[0].corners, expected, atol=1.0)
    result = RangingPipeline(calibration, config).estimate(image)
    assert result.valid, result.reason
    assert result.depth_m == pytest.approx(.5, abs=.01)
    assert result.range_m >= result.depth_m


@pytest.mark.parametrize('translation,yaw', [((0, 0, .5), 0), ((0, 0, .75), 0),
                                             ((0, 0, .6), 30)])
def test_real_detection_and_ranging(calibration, config, translation, yaw):
    image = render_tag(calibration, config, translation, yaw_deg=yaw)
    result = RangingPipeline(calibration, config).estimate(image)
    assert result.valid, result.reason
    assert result.depth_m == pytest.approx(translation[2], abs=.015)
    assert result.reprojection_rms_px < 2


def test_real_wrong_id_blank_and_no_stale_value(calibration, config, blank):
    pipeline = RangingPipeline(calibration, config)
    assert pipeline.estimate(render_tag(calibration, config, (0, 0, .5))).valid
    for image, reason in [(blank, 'no_tag'),
                           (render_tag(calibration, config, (0, 0, .5), tag_id=1), 'wrong_id')]:
        result = pipeline.estimate(image)
        assert not result.valid and result.reason == reason
        assert result.depth_m is result.range_m is result.width_depth_m is None
        assert result.translation_m is None


@pytest.mark.parametrize('corners,hamming,reason', [
    (square() * .1, 0, 'small_footprint'),
    (square() - [130, 0], 0, 'clipped_target'),
    (square()[[0, 2, 1, 3]], 0, 'invalid_corners'),
    (np.full((4, 2), np.nan), 0, 'invalid_corners'),
    (square(), 1, 'corrected_bits'),
])
def test_rejects_bad_detections(calibration, config, blank, corners, hamming, reason):
    result = RangingPipeline(calibration, config, FixedDetector([Detection(0, corners, hamming)])).estimate(blank)
    assert not result.valid and result.reason == reason
    assert result.depth_m is None


def test_duplicate_target_and_resolution_mismatch(calibration, config, blank):
    d = Detection(0, square())
    pipeline = RangingPipeline(calibration, config, FixedDetector([d, d]))
    assert pipeline.estimate(blank).reason == 'duplicate_target'
    assert pipeline.estimate(blank[:160, :160]).reason == 'calibration_size_mismatch'


@pytest.mark.parametrize('poses,reason', [
    ([], 'no_positive_finite_pose'),
    ([Pose(np.zeros(3), np.array([0, 0, .5]), 3.0)], 'poor_reprojection'),
    ([Pose(np.zeros(3), np.array([0, 0, 4.0]), .1)], 'outside_depth_limits'),
    ([Pose(np.zeros(3), np.array([0, 0, .5]), .1),
      Pose(np.array([0, .4, 0]), np.array([0, 0, .5]), .2)], 'ambiguous_pose'),
])
def test_pose_rejection_paths(calibration, config, blank, monkeypatch, poses, reason):
    monkeypatch.setattr('drone_ranging.perception.pipeline.solve_poses', lambda *args: poses)
    result = RangingPipeline(calibration, config, FixedDetector([Detection(0, square())])).estimate(blank)
    assert result.reason == reason and not result.valid
    assert result.depth_m is result.range_m is result.translation_m is None


def test_identical_pose_candidates_are_not_ambiguous(calibration, config, blank, monkeypatch):
    pose = Pose(np.zeros(3), np.array([.1, .1, .5]), .1)
    monkeypatch.setattr('drone_ranging.perception.pipeline.solve_poses', lambda *args: [pose, pose])
    pipeline = RangingPipeline(calibration, config, FixedDetector([Detection(0, square())]))
    result = pipeline.estimate(blank)
    assert result.valid
    assert result.range_m > result.depth_m


def test_real_ambiguous_view_is_rejected(calibration, config):
    image = render_tag(calibration, config, (.12, .03, 1.0))
    result = RangingPipeline(calibration, config).estimate(image)
    assert result.reason == 'ambiguous_pose'
    assert result.depth_m is None


def test_replay_provenance_is_not_live_freshness(calibration, config, blank):
    pipeline = RangingPipeline(calibration, config)
    frame = Frame(blank, FrameMetadata(9, 1))
    result = pipeline.process(frame)
    assert result['mode'] == 'offline_replay'
    assert result['control_eligible'] is False
    assert result['metadata']['receive_timestamp_ns'] == 1
    assert result['calibration_id'] == calibration.config_id
    assert overlay(blank, result['estimate']).shape == (320, 320, 3)


def test_detector_cleanup_survives_repeated_create_and_destroy(calibration, config):
    # pupil-apriltags frees tag families before destroying the detector (use-after-free);
    # AprilTagDetector detaches them first. Churn many detectors to exercise that path.
    image = render_tag(calibration, config, (0, 0, .5))
    release_detector(None)
    for _ in range(50):
        assert len(AprilTagDetector(config).detect(image)) == 1
        gc.collect()


def test_orientation_only_ambiguity_accepted_within_position_tolerance(calibration, config, blank, monkeypatch):
    from dataclasses import replace
    best = Pose(np.zeros(3), np.array([0.02, 0, .5]), .1)
    flipped = Pose(np.array([0, .4, 0]), np.array([0.02, 0, .5004]), .2)  # tilt differs, position ~same
    monkeypatch.setattr('drone_ranging.perception.pipeline.solve_poses', lambda *args: [best, flipped])
    tolerant = replace(config, ambiguity_position_tolerance=0.01)
    result = RangingPipeline(calibration, tolerant, FixedDetector([Detection(0, square())])).estimate(blank)
    assert result.valid and result.reason == 'valid_orientation_ambiguous'
    assert result.depth_m == pytest.approx(.5)
    strict = RangingPipeline(calibration, config, FixedDetector([Detection(0, square())])).estimate(blank)
    assert strict.reason == 'ambiguous_pose'


def test_ambiguity_with_position_disagreement_still_rejected(calibration, config, blank, monkeypatch):
    from dataclasses import replace
    best = Pose(np.zeros(3), np.array([0, 0, .5]), .1)
    other = Pose(np.array([0, .4, 0]), np.array([0, 0, .52]), .2)  # 4% depth disagreement
    monkeypatch.setattr('drone_ranging.perception.pipeline.solve_poses', lambda *args: [best, other])
    tolerant = replace(config, ambiguity_position_tolerance=0.01)
    result = RangingPipeline(calibration, tolerant, FixedDetector([Detection(0, square())])).estimate(blank)
    assert result.reason == 'ambiguous_pose' and not result.valid


def test_ambiguity_tolerance_bounds():
    from drone_ranging.config import RangingConfig
    with pytest.raises(ValueError):
        RangingConfig(ambiguity_position_tolerance=0.1)
