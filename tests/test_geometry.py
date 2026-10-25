from dataclasses import replace

import cv2
import numpy as np
import pytest

from drone_ranging.perception.geometry import object_corners, solve_poses, width_depth
from drone_ranging.synthetic import front_facing_rotation


def project(c, translation, yaw=0, roll=0):
    rvec = front_facing_rotation(yaw, roll)
    points, _ = cv2.projectPoints(object_corners(0.1), rvec, np.array(translation, np.float64),
                                  c.matrix, c.coefficients)
    return points.reshape(4, 2)


@pytest.mark.parametrize('translation,yaw,roll', [
    ((0, 0, .5), 0, 0), ((0, 0, 1), 0, 0),
    ((.13, -.05, .8), 25, 0), ((-.1, .06, 1.1), -35, 20),
    ((.01, .02, .6), 0, 90), ((0, 0, .7), 0, 180),
])
def test_known_pose_recovers_metric_translation(calibration, translation, yaw, roll):
    corners = project(calibration, translation, yaw, roll)
    poses = solve_poses(corners, calibration, .1)
    assert poses
    assert poses[0].rms_px < 1e-5
    np.testing.assert_allclose(poses[0].translation, translation, rtol=.01, atol=1e-5)
    rotation = cv2.Rodrigues(poses[0].rotation_vector)[0]
    expected = cv2.Rodrigues(front_facing_rotation(yaw, roll))[0]
    np.testing.assert_allclose(rotation, expected, atol=1e-5)


def test_distortion_is_corrected_exactly_once(calibration):
    c = replace(calibration, distortion=(-.25, .12, .002, -.001, .01))
    t = (.18, .10, .65)
    corners = project(c, t, 25)
    best = solve_poses(corners, c, .1)[0]
    np.testing.assert_allclose(best.translation, t, atol=1e-5)
    front = project(c, t)
    assert width_depth(front, c, .1) == pytest.approx(t[2], rel=1e-5)


def test_resizing_preserves_depth_and_range(calibration):
    corners = project(calibration, (.12, .03, .7), 30)
    half = calibration.scaled(160, 160)
    scaled_corners = (corners + .5) * .5 - .5
    a = solve_poses(corners, calibration, .1)[0]
    b = solve_poses(scaled_corners, half, .1)[0]
    np.testing.assert_allclose(a.translation, b.translation, atol=1e-8)
    assert width_depth(corners, calibration, .1) == pytest.approx(width_depth(scaled_corners, half, .1))
    assert half.config_id != calibration.config_id


def test_width_baseline_has_expected_yaw_bias(calibration):
    front = project(calibration, (0, 0, .75))
    tilted = project(calibration, (0, 0, .75), 30)
    assert width_depth(front, calibration, .1) == pytest.approx(.75)
    assert width_depth(tilted, calibration, .1) > .75 * 1.14
    assert solve_poses(tilted, calibration, .1)[0].translation[2] == pytest.approx(.75)


def test_nonfinite_and_nonpositive_solutions_removed(calibration, monkeypatch):
    monkeypatch.setattr(cv2, 'solvePnPGeneric', lambda *a, **kw:
        (3, [np.zeros(3)] * 3, [np.array([0, 0, -1]), np.array([0, 0, np.nan]),
                                np.array([0, 0, np.inf])], None))
    assert solve_poses(project(calibration, (0, 0, .5)), calibration, .1) == []


def test_incorrect_corner_order_does_not_recover_pose(calibration):
    corners = project(calibration, (.04, .02, .5), 30)
    poses = solve_poses(corners[[0, 2, 1, 3]], calibration, .1)
    assert not poses or poses[0].rms_px > 2


@pytest.mark.parametrize('roll', list(range(0, 360, 15)))
def test_solver_basis_change_preserves_coded_orientation(calibration, roll):
    corners = project(calibration, (.02, -.03, .75), 20, roll)
    best = solve_poses(corners, calibration, .1)[0]
    assert best.rms_px < 1e-5
    np.testing.assert_allclose(best.translation, [.02, -.03, .75], atol=1e-6)
    np.testing.assert_allclose(cv2.Rodrigues(best.rotation_vector)[0],
                               cv2.Rodrigues(front_facing_rotation(20, roll))[0], atol=1e-5)
