import numpy as np
import cv2
import pytest

from drone_ranging.acquisition.recording import FrameMetadata, Recording, RecordingWriter
from drone_ranging.calibration import (CalibrationView, CheckerboardSpec, detect_checkerboard,
                                       fit_calibration, sharpness, split_validation)
from drone_ranging.cli import main
from drone_ranging.config import Calibration
from drone_ranging.jsonio import read_json
from drone_ranging.synthetic import render_checkerboard

TRUTH = Calibration(324, 244, 200.0, 202.0, 160.0, 121.0, (0, 0, 0, 0, 0), "truth")
SPEC = CheckerboardSpec(7, 5, 0.025, 0.0002)


def board_images(count=30, seed=0, calibration=TRUTH):
    rng = np.random.default_rng(seed)
    images = []
    for _ in range(count):
        angles = np.radians([*rng.uniform(-30, 30, 2), rng.uniform(-10, 10)])
        rotation = cv2.Rodrigues(angles)[0]
        z = rng.uniform(0.3, 0.45)
        u, v = rng.uniform(40, calibration.width - 40), rng.uniform(40, calibration.height - 40)
        center = np.array([(u - calibration.cx) / calibration.fx * z,
                           (v - calibration.cy) / calibration.fy * z, z])
        translation = center - rotation @ np.array([3 * SPEC.square_size_m, 2 * SPEC.square_size_m, 0])
        images.append(render_checkerboard(calibration, SPEC.columns, SPEC.rows, SPEC.square_size_m,
                                          cv2.Rodrigues(rotation)[0].ravel(), translation))
    return images


@pytest.fixture(scope="module")
def views():
    found = []
    for index, image in enumerate(board_images()):
        corners = detect_checkerboard(image, SPEC)
        if corners is not None:
            found.append(CalibrationView(index, corners, sharpness(image)))
    assert len(found) >= 25
    return found


def test_detects_ordered_corners_matching_projection():
    rvec, tvec = np.zeros(3), np.array([-0.075, -0.05, 0.4])
    image = render_checkerboard(TRUTH, 7, 5, 0.025, rvec, tvec)
    corners = detect_checkerboard(image, SPEC)
    expected = cv2.projectPoints(SPEC.object_points().astype(np.float64), rvec, tvec,
                                 TRUTH.matrix, TRUTH.coefficients)[0].reshape(-1, 2)
    errors = np.linalg.norm(corners - expected, axis=1)
    reversed_errors = np.linalg.norm(corners[::-1] - expected, axis=1)
    # A symmetric board may be reported in reverse order; either is self-consistent.
    assert min(errors.max(), reversed_errors.max()) < 0.3
    assert detect_checkerboard(np.full((244, 324), 255, np.uint8), SPEC) is None


def test_fit_recovers_intrinsics_with_held_out_validation(views):
    validation = split_validation([v.view_id for v in views], 5)
    result = fit_calibration(views, SPEC, 324, 244, validation, source="synthetic test")
    c = result.calibration
    assert result.accepted
    assert c.fx == pytest.approx(200, rel=0.01) and c.fy == pytest.approx(202, rel=0.01)
    assert c.cx == pytest.approx(160, abs=2) and c.cy == pytest.approx(121, abs=2)
    report = result.report
    assert set(report["validation_view_ids"]) == set(validation)
    assert not set(report["validation_view_ids"]) & set(report["training_view_ids"])
    assert report["validation_rms_px"] < 0.5
    assert len(report["validation_views"]) == len(validation)
    assert all(v["sharpness"] > 0 for v in report["training_views"])
    assert report["validation_residual_regions"]["center"]["corners"] > 0
    assert "held-out target met" in c.provenance


def test_failed_target_is_marked_rejected(views):
    validation = split_validation([v.view_id for v in views], 5)
    result = fit_calibration(views, SPEC, 324, 244, validation, source="synthetic",
                             max_validation_rms_px=1e-6)
    assert not result.accepted
    assert "REJECTED" in result.calibration.provenance
    assert any("do not use" in w for w in result.report["warnings"])


def test_rejects_insufficient_or_inconsistent_views(views):
    ids = [v.view_id for v in views]
    with pytest.raises(ValueError, match="training"):
        fit_calibration(views[:10], SPEC, 324, 244, ids[:5], source="s")
    with pytest.raises(ValueError, match="held-out"):
        fit_calibration(views, SPEC, 324, 244, ids[:2], source="s")
    with pytest.raises(ValueError, match="not among"):
        fit_calibration(views, SPEC, 324, 244, [9999], source="s")
    with pytest.raises(ValueError, match="Duplicate"):
        fit_calibration(views + views[:1], SPEC, 324, 244, ids[:5], source="s")
    bad = [CalibrationView(views[0].view_id, views[0].corners[:-1])] + views[1:]
    with pytest.raises(ValueError, match="malformed"):
        fit_calibration(bad, SPEC, 324, 244, ids[1:6], source="s")


def test_split_is_deterministic():
    assert split_validation([9, 1, 5, 3, 7, 2], 3) == [3, 9]
    with pytest.raises(ValueError):
        split_validation([1, 2], 1)


def test_spec_validation():
    with pytest.raises(ValueError):
        CheckerboardSpec(2, 5, 0.02)
    with pytest.raises(ValueError):
        CheckerboardSpec(7, 5, 0.0)
    with pytest.raises(ValueError):
        CheckerboardSpec(7, 5, 0.02, -1.0)


def test_calibrate_cli_writes_usable_calibration(tmp_path):
    images = board_images(32, seed=1) + [np.full((244, 324), 200, np.uint8)]
    with RecordingWriter(tmp_path / "rec", {"kind": "synthetic calibration"}) as writer:
        for index, image in enumerate(images):
            writer.append(image, FrameMetadata(frame_id=index, receive_timestamp_ns=index))
    out = tmp_path / "cal"
    assert main(["calibrate", str(tmp_path / "rec"), "--columns", "7", "--rows", "5",
                 "--square-m", "0.025", "--output", str(out)]) == 0
    calibration = Calibration.load(out / "calibration.json")
    report = read_json(out / "calibration_report.json")
    assert calibration.fx == pytest.approx(200, rel=0.01)
    assert report["calibration_id"] == calibration.config_id
    assert 32 in report["undetected_frame_ids"]
    assert report["recording"]["frames_sha256"] == Recording(tmp_path / "rec").manifest["frames_sha256"]
    assert not (out / "INCOMPLETE").exists()
    assert main(["calibrate", str(tmp_path / "rec"), "--columns", "7", "--rows", "5",
                 "--square-m", "0.025", "--output", str(tmp_path / "strict"),
                 "--max-validation-rms-px", "0.000001"]) == 3
    assert (tmp_path / "strict" / "calibration.rejected.json").exists()
    assert not (tmp_path / "strict" / "calibration.json").exists()
