from dataclasses import replace

import pytest

from drone_ranging.control.controller import ControlLimits, Measurement
from drone_ranging.control.flight import (FlightEnvelope, FlightSession, Setpoint, SetpointShaper,
                                          Telemetry, evaluate_health)
from drone_ranging.control.coordinator import FlightCommand
from drone_ranging.control.mounting import NOMINAL_FORWARD, CameraMount
from drone_ranging.control.supervisor import FlightState, Supervisor, OperatorInput, Health, VehicleStatus

LIMITS = ControlLimits(track_dropout_s=0.4)
MOUNT = CameraMount(NOMINAL_FORWARD, True, "test")
ENV = FlightEnvelope()


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.t += s


class FakeIO:
    """Scripted world. ``script`` maps tick index -> dict of changes."""

    def __init__(self, clock, script=None, depth=0.9):
        self.clock, self.script, self.tick = clock, script or {}, -1
        self.depth, self.tag_visible, self.link = depth, True, True
        self.vbat, self.xy, self.pending_keys = 4.0, (0.0, 0.0), []
        self.commander = None

    def keys(self):
        self.tick += 1
        for key, value in self.script.get(self.tick, {}).items():
            if key == "keys":
                self.pending_keys.extend(value)
            else:
                setattr(self, key, value)
        keys, self.pending_keys = self.pending_keys, []
        return keys

    def measurement(self):
        if not self.tag_visible:
            return Measurement(self.tick, False, age_s=0.1), {"state": "invalid"}
        return Measurement(self.tick, True, self.depth, 0.0, 0.1), {"state": "valid"}

    def telemetry(self):
        if not self.link:
            return None
        # The vehicle follows the commanded height exactly in this fake.
        z = self.commander.shaper_z() if self.commander else 0.0
        return Telemetry(self.clock(), self.vbat, self.xy[0], self.xy[1], z)

    def link_lost(self):
        return not self.link


class FakeCommander:
    def __init__(self):
        self.sent: list[Setpoint] = []
        self.session = None

    def send(self, setpoint):
        self.sent.append(setpoint)

    def shaper_z(self):
        return self.session.shaper.z if self.session else 0.0


def session(script, *, max_ticks=600, depth=0.9, envelope=ENV, limits=LIMITS, mount=MOUNT):
    clock = Clock()
    io = FakeIO(clock, script, depth)
    commander = FakeCommander()
    io.commander = commander
    log = []
    s = FlightSession(limits, mount, envelope, io, commander, log=log.append, clock=clock,
                      sleep=clock.sleep, max_ticks=max_ticks)
    commander.session = s
    return s, io, commander, log


def states(log):
    return [r["state"] for r in log]


def first_tick(log, state):
    return states(log).index(state)


def test_takeoff_hold_land_and_quit():
    s, io, cmd, log = session({0: {"keys": ["t"]}, 80: {"keys": ["q"]}})
    result = s.run()
    assert result.end_reason == "operator_quit"
    seq = [t["to"] for t in result.transitions]
    assert seq == ["READY", "TAKEOFF", "HOLD", "LAND", "DISARMED"]
    assert cmd.sent[-1].kind == "stop"
    assert max(sp.z for sp in cmd.sent) == pytest.approx(ENV.height_m)
    assert all(sp.vx == 0 and sp.vy == 0 for sp in cmd.sent)  # never tracked


def test_tracking_moves_toward_setpoint_and_respects_speed_limit():
    s, io, cmd, log = session({0: {"keys": ["t"]}, 60: {"keys": ["e"]}}, max_ticks=120)
    s.run()
    assert "TRACK" in states(log)
    moving = [sp for sp in cmd.sent if sp.kind == "position"]
    vx = [sp.vx for sp in moving]
    assert max(vx) > 0  # target farther than 0.75 m -> move forward (body +x)
    assert max(abs(v) for v in vx) <= LIMITS.max_speed_mps + 1e-9
    # The position reference advances forward, no faster than the speed limit allows.
    xs = [sp.x for sp in moving]
    assert xs[-1] > xs[0]
    period = LIMITS.command_period_s
    assert all(b - a <= LIMITS.max_speed_mps * period + 1e-9 for a, b in zip(xs, xs[1:]))
    assert xs[-1] - xs[0] <= LIMITS.max_displacement_m + 1e-9


def test_hold_sends_position_setpoints_at_takeoff_point():
    # Velocity-only hover drifted ~0.3 m in 20 s (g2-hover-01, g4-01); hold a position instead.
    s, io, cmd, log = session({0: {"keys": ["t"], "xy": (0.05, -0.02)}, 80: {"keys": ["q"]}})
    s.run()
    airborne = [sp for sp in cmd.sent if sp.kind != "stop"]
    assert airborne and all(sp.kind == "position" for sp in airborne)
    assert all((sp.x, sp.y) == (0.05, -0.02) for sp in airborne)


def test_without_position_at_arming_falls_back_to_hover():
    shaper = SetpointShaper(ENV)
    sp = shaper.update(FlightCommand(0.0, "takeoff"), 0.1)
    assert sp.kind == "hover" and sp.x is None
    shaper.set_reference((0.0, 0.0))
    assert shaper.update(FlightCommand(0.1, "takeoff"), 0.1).kind == "position"
    shaper.update(FlightCommand(0.2, "stop"), 0.1)
    assert shaper.ref_xy is None  # a new flight needs a new reference


def test_abort_key_stops_motors_immediately_and_exits():
    s, io, cmd, log = session({0: {"keys": ["t"]}, 60: {"keys": ["e"]}, 70: {"keys": [" "]}})
    result = s.run()
    assert result.end_reason.startswith("abort")
    assert log[-1]["state"] == "ABORT" and cmd.sent[-1].kind == "stop"
    assert len(log) == 71


def test_tag_loss_while_tracking_lands():
    s, io, cmd, log = session({0: {"keys": ["t"]}, 60: {"keys": ["e"]}, 70: {"tag_visible": False}},
                              max_ticks=200)
    s.run()
    lost = 70
    land = first_tick(log, "LAND")
    # Short gap rides through in TRACK with zero velocity, then HOLD, then LAND at vision_loss_land_s.
    assert log[lost]["state"] == "TRACK" and log[lost]["bounded_mps"] == 0.0
    assert land - lost == pytest.approx(LIMITS.vision_loss_land_s / LIMITS.command_period_s, abs=1)
    assert states(log)[-1] == "DISARMED"
    assert all(r["setpoint"] is None or r["setpoint"]["vx"] == 0 for r in log[lost:])


def test_brief_dropout_resumes_tracking_without_operator():
    s, io, cmd, log = session({0: {"keys": ["t"]}, 60: {"keys": ["e"]}, 70: {"tag_visible": False},
                               72: {"tag_visible": True}}, max_ticks=100)
    s.run()
    assert set(states(log)[70:100]) == {"TRACK"}


def test_link_loss_lands():
    s, io, cmd, log = session({0: {"keys": ["t"]}, 60: {"keys": ["e"]}, 70: {"link": False}},
                              max_ticks=120)
    s.run()
    assert log[70]["state"] == "LAND" and "link_lost" in log[70]["reason"]


def test_low_battery_lands_and_blocks_arming():
    s, io, cmd, log = session({0: {"keys": ["t"]}, 40: {"vbat": 2.9}}, max_ticks=80)
    s.run()
    land = first_tick(log, "LAND")
    assert 50 <= land <= 51 and "battery_low" in log[land]["reason"]  # debounced ~1 s
    s, io, cmd, log = session({0: {"vbat": 3.7, "keys": ["t"]}}, max_ticks=5)
    s.run()
    assert set(states(log)) == {"DISARMED"} and not cmd.sent


def test_brief_in_flight_sag_does_not_land():
    # Spin-up/climb dips below min_vbat_flight_v recover within a second.
    s, io, cmd, log = session({0: {"keys": ["t"]}, 40: {"vbat": 2.9}, 45: {"vbat": 3.5}}, max_ticks=80)
    s.run()
    assert "LAND" not in states(log)[:79]


def test_fence_breach_lands():
    s, io, cmd, log = session({0: {"keys": ["t"]}, 40: {"xy": (0.35, 0.0)}}, max_ticks=80)
    s.run()
    assert log[40]["state"] == "LAND" and "boundary_violation" in log[40]["reason"]


def test_fence_ignored_only_in_bench_props_off_mode():
    t = Telemetry(1.0, 4.0, 0.5, 0.0, 0.01)
    flight, _ = evaluate_health(1.0, t, False, ENV, (0.0, 0.0), True)
    bench, detail = evaluate_health(1.0, t, False, replace(ENV, bench_props_off=True), (0.0, 0.0), True)
    assert not flight.in_boundary
    assert bench.in_boundary and detail["fence_disabled"] == "bench_props_off"


def test_takeoff_timeout_lands_when_height_not_reached():
    class Stuck(FakeCommander):
        def shaper_z(self):
            return 0.0  # props off / vehicle not climbing
    clock = Clock()
    io = FakeIO(clock, {0: {"keys": ["t"]}})
    commander = Stuck()
    io.commander = commander
    log = []
    s = FlightSession(LIMITS, MOUNT, ENV, io, commander, log=log.append, clock=clock,
                      sleep=clock.sleep, max_ticks=200)
    s.run()
    assert "auto_land:takeoff_timeout" in sum((r["notes"] for r in log), [])
    assert "HOLD" not in states(log) and states(log)[-1] == "DISARMED"


def test_bench_props_off_reaches_hold_on_commanded_ramp():
    class Stuck(FakeCommander):
        def shaper_z(self):
            return 0.0
    clock = Clock()
    io = FakeIO(clock, {0: {"keys": ["t"]}})
    commander = Stuck()
    io.commander = commander
    log = []
    s = FlightSession(LIMITS, MOUNT, replace(ENV, bench_props_off=True), io, commander,
                      log=log.append, clock=clock, sleep=clock.sleep, max_ticks=60)
    s.run()
    assert "HOLD" in states(log)


def test_unverified_mount_never_tracks():
    mount = CameraMount(NOMINAL_FORWARD, False, "nominal")
    s, io, cmd, log = session({0: {"keys": ["t"]}, 60: {"keys": ["e"]}}, max_ticks=100, mount=mount)
    s.run()
    assert "TRACK" not in states(log)


def test_max_flight_time_lands():
    env = replace(ENV, max_flight_s=5.0)
    s, io, cmd, log = session({0: {"keys": ["t"]}}, max_ticks=200, envelope=env)
    s.run()
    assert "auto_land:max_flight_time" in sum((r["notes"] for r in log), [])
    assert states(log)[-1] == "DISARMED"


def test_exception_in_loop_sends_stop():
    s, io, cmd, log = session({0: {"keys": ["t"]}}, max_ticks=100)

    def boom():
        raise RuntimeError("camera thread died")
    original = io.measurement
    calls = {"n": 0}

    def measurement():
        calls["n"] += 1
        if calls["n"] == 50:
            boom()
        return original()
    io.measurement = measurement
    with pytest.raises(RuntimeError):
        s.run()
    assert cmd.sent[-1].kind == "stop"


def test_keyboard_interrupt_stops():
    s, io, cmd, log = session({0: {"keys": ["t"]}}, max_ticks=100)
    original = io.measurement
    calls = {"n": 0}

    def measurement():
        calls["n"] += 1
        if calls["n"] == 40:
            raise KeyboardInterrupt
        return original()
    io.measurement = measurement
    result = s.run()
    assert result.end_reason == "abort:keyboard_interrupt" and cmd.sent[-1].kind == "stop"


def test_shaper_land_ramp_ends_in_stop():
    shaper = SetpointShaper(ENV)
    for k in range(30):
        shaper.update(FlightCommand(k * 0.1, "takeoff"), 0.1)
    assert shaper.z == pytest.approx(ENV.height_m)
    kinds = [shaper.update(FlightCommand(3 + k * 0.1, "land"), 0.1).kind for k in range(40)]
    assert kinds[-1] == "stop" and shaper.landed


def test_envelope_hard_limits():
    with pytest.raises(ValueError):
        FlightEnvelope(height_m=0.8)
    with pytest.raises(ValueError):
        FlightEnvelope(fence_m=0.5)


def test_health_stale_telemetry_is_link_fault():
    t = Telemetry(0.0, 4.0, 0.0, 0.0, 0.4)
    health, _ = evaluate_health(1.0, t, False, ENV, None, True)
    assert not health.link_ok


def test_track_dropout_limit_validated():
    with pytest.raises(ValueError):
        ControlLimits(track_dropout_s=1.0)  # must be below vision_loss_land_s


def test_supervisor_dropout_counts_landing_timer_from_first_loss():
    sup = Supervisor(LIMITS)
    ok = Health(True, True, True, True)
    hover = VehicleStatus(True, False)
    sup.step(0.0, ok, OperatorInput(arm=True), VehicleStatus(False, True), False)
    sup.step(0.1, ok, OperatorInput(takeoff=True), VehicleStatus(False, True), False)
    sup.step(0.2, ok, OperatorInput(), hover, True)
    for k in range(6):
        sup.step(0.3 + 0.1 * k, ok, OperatorInput(), hover, True)
    assert sup.step(0.9, ok, OperatorInput(enable_tracking=True), hover, True).state == FlightState.TRACK
    assert sup.step(1.0, ok, OperatorInput(), hover, False).reason == "vision_dropout"
    assert sup.step(1.3, ok, OperatorInput(), hover, False).reason == "vision_dropout"
    assert sup.step(1.5, ok, OperatorInput(), hover, False).state == FlightState.HOLD
    assert sup.step(2.0, ok, OperatorInput(), hover, False).state == FlightState.LAND


# --- Firmware lock regression (props-off runs 02/03 never spun: firmware Locked after run 01) ---

def stop_times(cmd_log):
    return [t for t, sp in cmd_log if sp.kind == "stop"]


class TimedCommander(FakeCommander):
    def __init__(self, clock):
        super().__init__()
        self.clock, self.timed = clock, []

    def send(self, setpoint):
        super().send(setpoint)
        self.timed.append((self.clock(), setpoint))


def timed_session(script, *, max_ticks=600):
    clock = Clock()
    io = FakeIO(clock, script)
    commander = TimedCommander(clock)
    io.commander = commander
    log = []
    s = FlightSession(LIMITS, MOUNT, ENV, io, commander, log=log.append, clock=clock,
                      sleep=clock.sleep, max_ticks=max_ticks)
    commander.session = s
    return s, io, commander, log


def assert_stop_stream(times):
    from drone_ranging.control.flight import POST_STOP_STREAM_S
    assert times and times[-1] - times[0] >= POST_STOP_STREAM_S - 0.1
    gaps = [b - a for a, b in zip(times, times[1:])]
    assert max(gaps) <= 0.2  # well inside the firmware's 0.5 s/2 s watchdogs


def test_abort_streams_stops_past_firmware_flying_window():
    s, io, cmd, log = timed_session({0: {"keys": ["t"]}, 60: {"keys": [" "]}})
    s.run()
    assert_stop_stream(stop_times(cmd.timed))


def test_landing_streams_stops_before_quitting():
    s, io, cmd, log = timed_session({0: {"keys": ["t"]}, 60: {"keys": ["q"]}})
    result = s.run()
    assert result.end_reason == "operator_quit"
    assert_stop_stream(stop_times(cmd.timed))
    assert cmd.sent[-1].kind == "stop"


def test_keyboard_interrupt_reports_abort_and_streams_stops():
    s, io, cmd, log = timed_session({0: {"keys": ["t"]}}, max_ticks=100)
    original, calls = io.measurement, {"n": 0}

    def measurement():
        calls["n"] += 1
        if calls["n"] == 40:
            raise KeyboardInterrupt
        return original()
    io.measurement = measurement
    result = s.run()
    assert result.final_state == "ABORT"
    assert_stop_stream(stop_times(cmd.timed))


def test_locked_firmware_refuses_arming():
    class LockedIO(FakeIO):
        def telemetry(self):
            t = super().telemetry()
            return replace(t, supervisor_info=0x40 | 0x04)
    clock = Clock()
    io = LockedIO(clock, {0: {"keys": ["t"]}})
    cmd = FakeCommander()
    io.commander = cmd
    log = []
    s = FlightSession(LIMITS, MOUNT, ENV, io, cmd, log=log.append, clock=clock, sleep=clock.sleep,
                      max_ticks=10)
    s.run()
    assert set(states(log)) == {"DISARMED"} and not cmd.sent
    assert any("firmware_locked" in r["reason"] for r in log)


def test_refused_arm_is_not_retried_when_battery_recovers():
    # f06-vis-01: 't' refused at 3.78 V kept requesting arm every tick; a voltage rebound
    # would then have started the motors with no operator action.
    s, io, cmd, log = session({0: {"vbat": 3.7, "keys": ["t"]}, 20: {"vbat": 4.1}}, max_ticks=60)
    s.run()
    assert set(states(log)) == {"DISARMED"} and not cmd.sent
    assert sum(r["operator"]["arm"] for r in log) == 1
    assert any("takeoff_cancelled:arm_refused" in r["notes"] for r in log)
    # A new key press after the recovery works normally.
    s, io, cmd, log = session({0: {"vbat": 3.7, "keys": ["t"]}, 20: {"vbat": 4.1, "keys": ["t"]}},
                              max_ticks=80)
    s.run()
    assert "HOLD" in states(log)


def test_firmware_lock_in_air_lands():
    t = Telemetry(1.0, 4.0, 0.0, 0.0, 0.4, supervisor_info=0x80)
    health, _ = evaluate_health(1.0, t, False, ENV, None, True)
    assert not health.firmware_ok and "firmware_locked" in health.faults()
