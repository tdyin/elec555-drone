from dataclasses import replace
import math
from pathlib import Path

import numpy as np
import pytest

from drone_ranging.control.controller import (ControlLimits, ControllerState, Measurement,
                                              assess, step)
from drone_ranging.control.mounting import NOMINAL_FORWARD, CameraMount

LIMITS = ControlLimits()
CONFIGS = Path(__file__).parents[1] / "configs"


def m(depth, lateral=0.0, age=0.05, valid=True, frame_id=1):
    return Measurement(frame_id, valid, depth, lateral, age)


def test_config_file_loads_and_plan_caps_are_enforced():
    loaded = ControlLimits.load(CONFIGS / "control.json")
    assert replace(loaded, provenance=LIMITS.provenance, track_dropout_s=0.0, max_age_s=0.25,
                   kp_per_s=LIMITS.kp_per_s, deadband_m=LIMITS.deadband_m) == LIMITS
    assert loaded.track_dropout_s == 0.4  # deliberate: ~7 fps JPEG stream (see CLAUDE.md)
    assert (loaded.kp_per_s, loaded.deadband_m) == (1.0, 0.03)  # owner choice after g4-03
    assert loaded.max_speed_mps == 0.1 and loaded.max_displacement_m == 0.2  # caps unchanged
    for override in ({"max_speed_mps": 0.2}, {"max_displacement_m": 0.3}, {"max_age_s": 0.7},
                     {"setpoint_m": 1.2}, {"kp_per_s": 0.0}, {"max_bearing_deg": 90},
                     {"provenance": " "}, {"deadband_m": math.nan}):
        with pytest.raises(ValueError):
            ControlLimits(**override)


def test_too_far_moves_toward_and_too_near_moves_away():
    out, _ = step(m(0.95), ControllerState(), LIMITS, 0.1)
    assert out.velocity_mps > 0 and out.reason == "tracking"
    out, _ = step(m(0.55), ControllerState(), LIMITS, 0.1)
    assert out.velocity_mps < 0


def test_deadband_requests_zero_but_decelerates_within_accel_limit():
    out, state = step(m(0.78), ControllerState(0.05, 0.0), LIMITS, 0.1)
    assert out.reason == "in_deadband" and out.requested_mps == 0
    assert out.velocity_mps == pytest.approx(0.03) and "acceleration" in out.limited_by
    out, _ = step(m(0.78), state, LIMITS, 0.1)
    assert out.velocity_mps == pytest.approx(0.01)


def test_speed_and_acceleration_bounds():
    state = ControllerState()
    velocities = []
    for _ in range(20):
        out, state = step(m(1.0), state, LIMITS, 0.1)
        velocities.append(out.velocity_mps)
    assert max(velocities) <= LIMITS.max_speed_mps + 1e-12
    assert np.all(np.abs(np.diff([0.0] + velocities)) <= LIMITS.max_accel_mps2 * 0.1 + 1e-12)
    out, _ = step(m(1.0), ControllerState(0.1, 0.0), LIMITS, 0.1)
    assert out.requested_mps == pytest.approx(0.125) and "speed" in out.limited_by


def test_displacement_budget_is_never_exceeded():
    state = ControllerState(0.1, 0.195)
    out, state = step(m(1.0), state, LIMITS, 0.1)
    assert state.displacement_m == pytest.approx(0.2)
    assert out.velocity_mps == pytest.approx(0.05) and "displacement_budget" in out.limited_by
    out, state = step(m(1.0), state, LIMITS, 0.1)
    assert out.velocity_mps == 0 and state.displacement_m == pytest.approx(0.2)
    out, state = step(m(0.55), state, LIMITS, 0.1)
    assert out.velocity_mps < 0  # moving back is permitted


@pytest.mark.parametrize("measurement, reason", [
    (m(0.9, valid=False), "invalid_measurement"),
    (m(None), "invalid_measurement"),
    (m(math.nan), "invalid_measurement"),
    (m(0.9, age=None), "unknown_measurement_age"),
    (m(0.9, age=-0.01), "unknown_measurement_age"),
    (m(0.9, age=0.26), "stale_measurement"),
    (m(1.2), "outside_envelope"),
    (m(0.4), "outside_envelope"),
    (m(0.9, lateral=0.3), "outside_field_of_view"),
])
def test_bad_measurements_stop_translation_immediately(measurement, reason):
    out, state = step(measurement, ControllerState(0.1, 0.05), LIMITS, 0.1)
    assert out.reason == reason and out.velocity_mps == 0
    assert state == ControllerState(0.0, 0.05)
    assert assess(measurement, LIMITS) == reason


@pytest.mark.parametrize("dt", [0.0, -0.1, 0.6, math.inf, True])
def test_bad_period_stops(dt):
    out, state = step(m(0.9), ControllerState(0.1, 0.0), LIMITS, dt)
    assert out.reason == "bad_period" and out.velocity_mps == 0 and state.velocity_mps == 0


def test_closed_loop_replay_settles_without_overshoot():
    depth, state, history = 0.9, ControllerState(), []
    for _ in range(150):
        out, state = step(m(depth), state, LIMITS, 0.1)
        depth -= out.velocity_mps * 0.1
        history.append(depth)
    assert abs(history[-1] - 0.75) <= LIMITS.deadband_m
    assert min(history) >= 0.75 - LIMITS.deadband_m
    assert abs(0.9 - history[-1]) <= LIMITS.max_displacement_m


def test_mount_maps_optical_axis_to_body_and_requires_verification():
    nominal = CameraMount.load(CONFIGS / "mount.nominal.json")
    assert not nominal.verified
    with pytest.raises(ValueError, match="not verified"):
        nominal.body_velocity(0.1)
    verified = CameraMount(NOMINAL_FORWARD, True, "test fixture")
    assert verified.body_velocity(0.1) == (0.1, 0.0, 0.0)
    rearward = CameraMount(((0, 0, -1), (1, 0, 0), (0, -1, 0)), True, "test")
    assert rearward.body_velocity(0.1) == (-0.1, 0.0, 0.0)


def test_mount_rejects_misaligned_or_invalid_rotations():
    angle = np.radians(20)
    pitched = np.array([[np.cos(angle), 0, np.sin(angle)], [0, 1, 0],
                        [-np.sin(angle), 0, np.cos(angle)]]) @ np.array(NOMINAL_FORWARD)
    with pytest.raises(ValueError, match="horizontal"):
        CameraMount(pitched.tolist(), True, "pitched").body_velocity(0.1)
    with pytest.raises(ValueError, match="rotation"):
        CameraMount(((1, 0, 0), (0, 1, 0), (0, 0, -1)), True, "mirrored")
    with pytest.raises(ValueError, match="rotation"):
        CameraMount(((2, 0, 0), (0, 1, 0), (0, 0, 1)), True, "scaled")
