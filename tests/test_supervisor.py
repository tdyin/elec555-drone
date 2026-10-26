from pathlib import Path

import pytest

from drone_ranging.control.controller import ControlLimits, Measurement
from drone_ranging.control.coordinator import FlightCoordinator, MockCommandSink
from drone_ranging.control.mounting import NOMINAL_FORWARD, CameraMount
from drone_ranging.control.supervisor import (FlightState, Health, OperatorInput, Supervisor,
                                              VehicleStatus)

LIMITS = ControlLimits()
OK = Health(True, True, True, True)
LANDED, HOVER, AIR = VehicleStatus(False, True), VehicleStatus(True, False), VehicleStatus(False, False)
S = FlightState


def airborne(supervisor, t=0.0):
    supervisor.step(t, OK, OperatorInput(arm=True), LANDED, False)
    supervisor.step(t + 0.1, OK, OperatorInput(takeoff=True), LANDED, False)
    assert supervisor.step(t + 0.2, OK, OperatorInput(), HOVER, False).state == S.HOLD
    return t + 0.2


def track(supervisor, t):
    for k in range(6):
        supervisor.step(t + 0.1 * (k + 1), OK, OperatorInput(), HOVER, True)
    t += 0.7
    decision = supervisor.step(t, OK, OperatorInput(enable_tracking=True), HOVER, True)
    assert decision.state == S.TRACK
    return t


def test_full_nominal_sequence():
    sup = Supervisor(LIMITS)
    t = track(sup, airborne(sup))
    assert sup.step(t + 0.1, OK, OperatorInput(disable_tracking=True), HOVER, True).state == S.HOLD
    assert sup.step(t + 0.2, OK, OperatorInput(land=True), HOVER, True).state == S.LAND
    assert sup.step(t + 0.3, OK, OperatorInput(), AIR, False).state == S.LAND
    d = sup.step(t + 0.4, OK, OperatorInput(), LANDED, False)
    assert d.state == S.DISARMED and d.reason == "landed"


def test_track_requires_operator_enable_and_continuous_freshness():
    sup = Supervisor(LIMITS)
    t = airborne(sup)
    for k in range(10):
        assert sup.step(t + 0.1 * (k + 1), OK, OperatorInput(), HOVER, True).state == S.HOLD
    sup2 = Supervisor(LIMITS)
    t = airborne(sup2)
    sup2.step(t + 0.1, OK, OperatorInput(), HOVER, True)
    d = sup2.step(t + 0.3, OK, OperatorInput(enable_tracking=True), HOVER, True)
    assert d.state == S.HOLD and d.reason.startswith("enable_refused")
    sup2.step(t + 0.4, OK, OperatorInput(), HOVER, False)  # breaks continuity
    sup2.step(t + 0.5, OK, OperatorInput(), HOVER, True)
    assert sup2.step(t + 0.9, OK, OperatorInput(enable_tracking=True), HOVER, True).state == S.HOLD
    assert sup2.step(t + 1.0, OK, OperatorInput(enable_tracking=True), HOVER, True).state == S.TRACK


def test_vision_loss_holds_then_lands_after_timeout():
    sup = Supervisor(LIMITS)
    t = track(sup, airborne(sup))
    d = sup.step(t + 0.1, OK, OperatorInput(), HOVER, False)
    assert d.state == S.HOLD and d.reason == "vision_lost" and d.command == "hold"
    assert sup.step(t + 0.6, OK, OperatorInput(enable_tracking=True), HOVER, False).state == S.HOLD
    d = sup.step(t + 1.1, OK, OperatorInput(), HOVER, False)
    assert d.state == S.LAND and d.reason == "vision_loss_timeout"


def test_recovery_within_timeout_holds_without_auto_resume():
    sup = Supervisor(LIMITS)
    t = track(sup, airborne(sup))
    sup.step(t + 0.1, OK, OperatorInput(), HOVER, False)
    reasons = [sup.step(t + 0.3 + 0.05 * k, OK, OperatorInput(), HOVER, True).reason
               for k in range(40)]
    assert reasons[0] == "vision_lost_hold" and "vision_recovered_hold" in reasons
    assert sup.state == S.HOLD
    assert sup.step(t + 3.0, OK, OperatorInput(enable_tracking=True), HOVER, True).state == S.TRACK


def test_single_valid_frame_does_not_cancel_landing():
    sup = Supervisor(LIMITS)
    t = track(sup, airborne(sup))
    sequence = [(0.1, False), (0.9, True), (1.0, False), (1.15, False)]
    decisions = [sup.step(t + dt, OK, OperatorInput(), HOVER, ready) for dt, ready in sequence]
    assert decisions[-1].state == S.LAND and decisions[-1].reason == "vision_loss_timeout"


def test_relapse_after_full_recovery_restarts_timer():
    sup = Supervisor(LIMITS)
    t = track(sup, airborne(sup))
    sup.step(t + 0.1, OK, OperatorInput(), HOVER, False)
    for k in range(8):
        sup.step(t + 0.2 + 0.1 * k, OK, OperatorInput(), HOVER, True)
    assert sup.step(t + 1.0, OK, OperatorInput(), HOVER, False).reason == "vision_lost_hold"
    assert sup.step(t + 2.0, OK, OperatorInput(), HOVER, False).state == S.LAND


def test_disable_tracking_cannot_cancel_vision_loss():
    sup = Supervisor(LIMITS)
    t = track(sup, airborne(sup))
    d = sup.step(t + 0.1, OK, OperatorInput(disable_tracking=True), HOVER, False)
    assert d.reason == "vision_lost"
    sup.step(t + 0.2, OK, OperatorInput(disable_tracking=True), HOVER, False)
    assert sup.step(t + 1.15, OK, OperatorInput(), HOVER, False).state == S.LAND


def test_clean_disengage_and_observation_hover_do_not_land_on_target_loss():
    sup = Supervisor(LIMITS)
    t = track(sup, airborne(sup))
    assert sup.step(t + 0.1, OK, OperatorInput(disable_tracking=True), HOVER, True).reason \
        == "operator_disable_tracking"
    for k in range(30):
        assert sup.step(t + 0.2 + 0.1 * k, OK, OperatorInput(), HOVER, False).state == S.HOLD
    observer = Supervisor(LIMITS)
    t = airborne(observer)
    for k in range(30):
        assert observer.step(t + 0.1 * (k + 1), OK, OperatorInput(), HOVER, False).state == S.HOLD


@pytest.mark.parametrize("health, reason", [
    (Health(False, True, True, True), "link_lost"),
    (Health(True, False, True, True), "positioning_invalid"),
    (Health(True, True, False, True), "battery_low"),
    (Health(True, True, True, False), "boundary_violation"),
])
def test_health_faults_override_tracking(health, reason):
    sup = Supervisor(LIMITS)
    t = track(sup, airborne(sup))
    d = sup.step(t + 0.1, health, OperatorInput(enable_tracking=True), HOVER, True)
    assert d.state == S.LAND and reason in d.reason


def test_abort_overrides_everything_and_requires_explicit_disarm():
    sup = Supervisor(LIMITS)
    t = track(sup, airborne(sup))
    d = sup.step(t + 0.1, OK, OperatorInput(abort=True, enable_tracking=True), HOVER, True)
    assert d.state == S.ABORT and d.command == "stop"
    assert sup.step(t + 0.2, OK, OperatorInput(disarm=True), AIR, False).state == S.ABORT
    assert sup.step(t + 0.3, OK, OperatorInput(arm=True), LANDED, False).state == S.ABORT
    assert sup.step(t + 0.4, OK, OperatorInput(disarm=True), LANDED, False).state == S.DISARMED
    s2 = Supervisor(LIMITS)
    assert s2.step(0, OK, OperatorInput(abort=True), LANDED, False).state == S.ABORT


def test_arming_and_takeoff_require_health():
    sup = Supervisor(LIMITS)
    bad = Health(True, False, True, True)
    assert sup.step(0, bad, OperatorInput(arm=True), LANDED, False).state == S.DISARMED
    assert sup.step(0.1, OK, OperatorInput(arm=True), AIR, False).reason == "arm_refused:not_landed"
    assert sup.step(0.2, OK, OperatorInput(arm=True), LANDED, False).state == S.READY
    assert sup.step(0.3, bad, OperatorInput(takeoff=True), LANDED, False).state == S.DISARMED
    with pytest.raises(ValueError):
        sup.step(0.1, OK, OperatorInput(), LANDED, False)


def run_coordinator(mount, measurements, enable_at=1.0):
    sink = MockCommandSink()
    coordinator = FlightCoordinator(LIMITS, mount, sink)
    coordinator.tick(0.0, measurements(0.0), OK, OperatorInput(arm=True), LANDED)
    coordinator.tick(0.1, measurements(0.1), OK, OperatorInput(takeoff=True), LANDED)
    records = []
    for k in range(2, 120):
        t = round(0.1 * k, 3)
        operator = OperatorInput(enable_tracking=abs(t - enable_at) < 1e-9)
        records.append(coordinator.tick(t, measurements(t), OK, operator, HOVER))
    return sink, records


def test_coordinator_refuses_tracking_with_unverified_mount():
    nominal = CameraMount.load(Path(__file__).parents[1] / "configs" / "mount.nominal.json")
    sink, records = run_coordinator(nominal, lambda t: Measurement(int(t * 10), True, 0.9, 0.0, 0.05))
    assert all(r["state"] != "TRACK" for r in records)
    assert all(c.velocity_body_mps is None for c in sink.commands)
    assert records[-1]["mount_rejection"] == "mount_unverified"


def test_coordinator_replay_with_detector_stall():
    """Track from 0.9 m; a detector stall makes measurements stale -> hold -> land."""
    mount = CameraMount(NOMINAL_FORWARD, True, "test fixture")
    stall_start = 6.0

    def measurement(t):
        if t < stall_start:
            return Measurement(int(t * 10), True, 0.9 - 0.02 * max(0.0, t - 1.0), 0.0, 0.05)
        last = int(stall_start * 10) - 1
        return Measurement(last, True, 0.8, 0.0, 0.05 + t - stall_start)

    sink, records = run_coordinator(mount, measurement)
    states = [r["state"] for r in records]
    assert "TRACK" in states
    velocities = [c.velocity_body_mps for c in sink.commands if c.kind == "velocity"]
    assert velocities and any(v[0] > 0 for v in velocities) and all(v[0] >= 0 and v[1] == 0 and v[2] == 0 for v in velocities)
    assert all(abs(v[0]) <= LIMITS.max_speed_mps + 1e-12 for v in velocities)
    lost = next(r for r in records if r["reason"] == "vision_lost")
    assert lost["time_s"] <= stall_start + LIMITS.max_age_s + 0.1 + 1e-9
    assert lost["command"] == "hold" and lost["velocity_body_mps"] is None
    landed = next(r for r in records if r["reason"] == "vision_loss_timeout")
    assert landed["time_s"] - lost["time_s"] == pytest.approx(LIMITS.vision_loss_land_s, abs=0.11)
    assert all(r["commanded_displacement_m"] <= LIMITS.max_displacement_m + 1e-12 for r in records)
    assert {"frame_id", "measurement_age_s", "state", "health", "requested_mps",
            "bounded_mps", "reason", "limits_id"} <= records[0].keys()
