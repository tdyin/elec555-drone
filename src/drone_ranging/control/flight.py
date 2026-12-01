"""Flight loop and command path (plan job F04/F05). Hardware-free; I/O is injected.

``FlightSession`` runs the coordinator at its command period and turns supervisor
intents into Crazyflie hover setpoints (body-frame velocity at an absolute Flow-deck
height) through ``SetpointShaper``. Health, operator keys, measurements, and the
commander are injected so every fault path can be exercised without a radio.

Safety properties enforced here (tests in ``tests/test_flight.py``):
* abort key -> stop setpoint (motors off) on the same tick, then exit;
* stale/missing tag while engaged -> zero translation, then land after
  ``vision_loss_land_s``;
* link/telemetry loss, low battery, fence breach -> land;
* takeoff that does not reach hover in time, or flight past ``max_flight_s`` -> land;
* any exception in the loop -> stop setpoint.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field, replace
import math
import time
from typing import Callable, Iterable, Protocol

from .controller import ControlLimits, Measurement
from .coordinator import FlightCommand, FlightCoordinator
from .mounting import CameraMount
from .supervisor import AIRBORNE, FlightState, Health, OperatorInput, VehicleStatus

HARD_MAX_HEIGHT_M = 0.6
HARD_MAX_FENCE_M = 0.40
# The Crazyflie firmware counts as "flying" for 2 s after the motors were above idle, and
# locks (reboot required) if setpoints stop for 2 s while flying. After any stop we keep
# streaming stop setpoints past that window so it settles in Landed, not Locked.
POST_STOP_STREAM_S = 3.0
# supervisor.info bits (crazyflie-firmware supervisor.c)
SUPERVISOR_TUMBLED, SUPERVISOR_LOCKED, SUPERVISOR_CRASHED = 0x20, 0x40, 0x80


@dataclass(frozen=True)
class FlightEnvelope:
    height_m: float = 0.40
    climb_mps: float = 0.20
    descend_mps: float = 0.15
    touchdown_m: float = 0.05
    settle_s: float = 1.0
    hover_tolerance_m: float = 0.10
    takeoff_timeout_s: float = 8.0
    fence_m: float = 0.30          # horizontal distance from the takeoff point (state estimate)
    ceiling_margin_m: float = 0.15
    # At rest before arming. g2-hover-01: 3.99 V at rest -> 3.58 V in hover, then ~-0.01 V/s.
    min_vbat_arm_v: float = 3.8
    # Under load, in the air. 3.0 V is the usual 1S LiPo load cutoff (and the firmware's
    # critical level); below it thrust fades and the cell is damaged. Must stay low for
    # low_vbat_s so spin-up and climb dips do not land the vehicle.
    min_vbat_flight_v: float = 3.0
    low_vbat_s: float = 1.0
    telemetry_timeout_s: float = 0.5
    max_flight_s: float = 90.0
    # Props-off bench tests: the state estimate never reaches hover height, so the
    # hover check uses the commanded ramp only. Never set for real flight.
    bench_props_off: bool = False

    def __post_init__(self) -> None:
        for name, value in asdict(self).items():
            if name == "bench_props_off":
                if type(value) is not bool:
                    raise ValueError("bench_props_off must be a boolean")
            elif isinstance(value, bool) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if self.height_m > HARD_MAX_HEIGHT_M:
            raise ValueError(f"height_m exceeds hard limit {HARD_MAX_HEIGHT_M}")
        if self.fence_m > HARD_MAX_FENCE_M:
            raise ValueError(f"fence_m exceeds hard limit {HARD_MAX_FENCE_M}")
        if self.touchdown_m >= self.height_m:
            raise ValueError("touchdown_m must be below height_m")


@dataclass(frozen=True)
class Setpoint:
    kind: str  # position | hover | stop
    vx: float = 0.0
    vy: float = 0.0
    z: float = 0.0
    x: float | None = None  # position kind: Flow-estimate reference, yaw held at 0
    y: float | None = None


class SetpointShaper:
    """Maps supervisor command intents to position/stop setpoints with height ramps.

    Velocity-only hover setpoints have no position memory, so a trim bias becomes drift
    (g2-hover-01 and g4-01: ~0.3 m forward in 20 s at vx = 0). With a horizontal
    reference the firmware position loop removes the bias; commanded velocities move
    the reference instead. Without a reference (no position at arming) it falls back
    to hover setpoints.
    """

    def __init__(self, envelope: FlightEnvelope):
        self.envelope = envelope
        self.z = 0.0
        self.at_height_since: float | None = None
        self.landed = True
        self.ref_xy: tuple[float, float] | None = None

    def set_reference(self, xy: tuple[float, float] | None) -> None:
        self.ref_xy = xy

    def _out(self, vx: float, vy: float) -> Setpoint:
        if self.ref_xy is None:
            return Setpoint("hover", vx, vy, self.z)
        return Setpoint("position", vx, vy, self.z, self.ref_xy[0], self.ref_xy[1])

    def update(self, command: FlightCommand, dt_s: float) -> Setpoint:
        e, kind = self.envelope, command.kind
        dt_s = min(max(dt_s, 0.0), 0.5)
        if kind == "stop":
            self.z, self.landed, self.at_height_since = 0.0, True, None
            self.ref_xy = None
            return Setpoint("stop")
        if kind == "land":
            self.at_height_since = None
            self.z = max(0.0, self.z - e.descend_mps * dt_s)
            if self.z <= e.touchdown_m:
                self.z, self.landed = 0.0, True
                self.ref_xy = None
                return Setpoint("stop")
            return self._out(0.0, 0.0)
        if kind in ("takeoff", "hold", "velocity"):
            self.landed = False
            if self.z < e.height_m:
                self.z = min(e.height_m, self.z + e.climb_mps * dt_s)
            if self.z >= e.height_m and self.at_height_since is None:
                self.at_height_since = command.time_s
            vx = vy = 0.0
            if kind == "velocity" and command.velocity_body_mps is not None:
                vx, vy = command.velocity_body_mps[0], command.velocity_body_mps[1]
            if self.ref_xy is not None:
                # Body frame == world frame: the Kalman reset zeroes yaw and setpoints hold it at 0.
                self.ref_xy = (self.ref_xy[0] + vx * dt_s, self.ref_xy[1] + vy * dt_s)
            return self._out(vx, vy)
        raise ValueError(f"Unknown command kind {kind!r}")

    def vehicle_status(self, now_s: float, estimated_z_m: float | None) -> VehicleStatus:
        e = self.envelope
        settled = self.at_height_since is not None and now_s - self.at_height_since >= e.settle_s
        if settled and not e.bench_props_off:
            settled = (estimated_z_m is not None and math.isfinite(estimated_z_m)
                       and abs(estimated_z_m - e.height_m) <= e.hover_tolerance_m)
        return VehicleStatus(at_hover=settled, landed=self.landed)


@dataclass(frozen=True)
class Telemetry:
    host_s: float
    vbat_v: float | None
    x_m: float | None
    y_m: float | None
    z_m: float | None
    supervisor_info: int | None = None
    motor_m1: int | None = None


def evaluate_health(now_s: float, telemetry: Telemetry | None, link_lost: bool,
                    envelope: FlightEnvelope, origin_xy: tuple[float, float] | None,
                    airborne: bool) -> tuple[Health, dict]:
    fresh = telemetry is not None and 0 <= now_s - telemetry.host_s <= envelope.telemetry_timeout_s
    link_ok = not link_lost and fresh
    detail: dict = {"telemetry_fresh": fresh}
    positioning_ok = battery_ok = in_boundary = False
    if fresh:
        values = (telemetry.x_m, telemetry.y_m, telemetry.z_m)
        positioning_ok = all(v is not None and math.isfinite(v) for v in values)
        threshold = envelope.min_vbat_flight_v if airborne else envelope.min_vbat_arm_v
        battery_ok = telemetry.vbat_v is not None and telemetry.vbat_v >= threshold
        if positioning_ok:
            offset = 0.0 if origin_xy is None else math.hypot(telemetry.x_m - origin_xy[0],
                                                              telemetry.y_m - origin_xy[1])
            ceiling = envelope.height_m + envelope.ceiling_margin_m
            in_boundary = offset <= envelope.fence_m and telemetry.z_m <= ceiling
            if envelope.bench_props_off:
                # On the table the Flow deck is below its ~8 cm minimum range, so the
                # x/y estimate drifts or jumps when the vehicle is touched (f05/f06 bench
                # runs: 8-30 cm). The fence is meaningless there; flight keeps it.
                in_boundary = True
                detail["fence_disabled"] = "bench_props_off"
            detail.update(fence_offset_m=offset, z_m=telemetry.z_m)
    firmware_ok = True
    if fresh and telemetry.supervisor_info is not None:
        bad = SUPERVISOR_TUMBLED | SUPERVISOR_LOCKED | SUPERVISOR_CRASHED
        firmware_ok = not telemetry.supervisor_info & bad
        detail["supervisor_info"] = telemetry.supervisor_info
    return Health(link_ok, positioning_ok, battery_ok, in_boundary, firmware_ok), detail


KEYS = {
    " ": "abort", "x": "abort", "\x1b": "abort",
    "t": "takeoff", "e": "enable_tracking", "d": "disable_tracking", "l": "land", "q": "quit",
}

HELP = ("keys: SPACE/x/Esc = ABORT (motors off)  t = takeoff  e = enable tracking  "
        "d = disable tracking  l = land  q = land and quit")


class Commander(Protocol):
    def send(self, setpoint: Setpoint) -> None: ...


class FlightIO(Protocol):
    """Everything the loop reads from the outside world."""

    def keys(self) -> Iterable[str]: ...
    def measurement(self) -> tuple[Measurement, dict]: ...
    def telemetry(self) -> Telemetry | None: ...
    def link_lost(self) -> bool: ...


@dataclass
class SessionResult:
    end_reason: str
    final_state: str
    ticks: int
    max_tick_overrun_s: float
    transitions: list[dict] = field(default_factory=list)


class _ShapingSink:
    def __init__(self, shaper: SetpointShaper, commander: Commander):
        self.shaper, self.commander = shaper, commander
        self.last_time: float | None = None
        self.last: Setpoint | None = None

    def send(self, command: FlightCommand) -> None:
        dt = 0.0 if self.last_time is None else command.time_s - self.last_time
        self.last_time = command.time_s
        self.last = self.shaper.update(command, dt)
        self.commander.send(self.last)


class FlightSession:
    def __init__(self, limits: ControlLimits, mount: CameraMount, envelope: FlightEnvelope,
                 io: FlightIO, commander: Commander, *, log: Callable[[dict], None] = lambda r: None,
                 status: Callable[[str], None] = lambda s: None,
                 clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep, max_ticks: int | None = None):
        self.limits, self.envelope, self.io, self.commander = limits, envelope, io, commander
        self.shaper = SetpointShaper(envelope)
        self.sink = _ShapingSink(self.shaper, commander)
        self.coordinator = FlightCoordinator(limits, mount, self.sink)
        self._log, self._status, self._clock, self._sleep = log, status, clock, sleep
        self.max_ticks = max_ticks
        self.origin_xy: tuple[float, float] | None = None
        self._takeoff_since: float | None = None
        self._airborne_since: float | None = None
        self._vbat_low_since: float | None = None
        self._pending_takeoff = self._quit = self._arm_attempted = False
        self._last_stop_s: float | None = None

    def _operator(self, now_s: float, keys: Iterable[str], state: FlightState) -> tuple[OperatorInput, list[str]]:
        actions = [KEYS[k] for k in keys if k in KEYS]
        requests: dict[str, bool] = {}
        notes: list[str] = [f"key:{action}" for action in actions]
        for action in actions:
            self._status(f"key: {action}")
        for action in actions:
            if action == "abort":
                requests["abort"] = True
            elif action == "quit":
                self._quit = True
                requests["land"] = True
            elif action == "takeoff":
                self._pending_takeoff = True
            else:
                requests[action] = True
        # One key press = one arming attempt. If arming is refused (e.g. battery low), the
        # request is dropped: a later recovery must never start the motors by itself.
        if self._pending_takeoff:
            if state == FlightState.DISARMED and not self._arm_attempted:
                requests["arm"] = True
                self._arm_attempted = True
            elif state == FlightState.READY:
                requests["takeoff"] = True
                self._pending_takeoff = self._arm_attempted = False
            else:
                if state == FlightState.DISARMED:
                    notes.append("takeoff_cancelled:arm_refused")
                self._pending_takeoff = self._arm_attempted = False
        if state == FlightState.TAKEOFF and self._takeoff_since is not None \
                and now_s - self._takeoff_since > self.envelope.takeoff_timeout_s:
            requests["land"] = True
            notes.append("auto_land:takeoff_timeout")
        if state in AIRBORNE and self._airborne_since is not None \
                and now_s - self._airborne_since > self.envelope.max_flight_s:
            requests["land"] = True
            notes.append("auto_land:max_flight_time")
        return OperatorInput(**requests), notes

    def _stop(self) -> None:
        """Stop motors now, then keep streaming stops so the firmware does not lock."""
        end = self._clock() + POST_STOP_STREAM_S
        while True:
            try:
                self.commander.send(Setpoint("stop"))
            except Exception:  # noqa: BLE001 - best effort; the link may already be gone
                return
            if self._clock() >= end:
                return
            self._sleep(0.1)

    def _debounce_battery(self, now: float, health: Health, detail: dict, airborne: bool) -> Health:
        """In the air, a low reading only counts once it has lasted low_vbat_s."""
        if health.battery_ok or not airborne or not detail.get("telemetry_fresh"):
            self._vbat_low_since = None
            return health
        if self._vbat_low_since is None:
            self._vbat_low_since = now
        if now - self._vbat_low_since < self.envelope.low_vbat_s:
            detail["battery_low_for_s"] = round(now - self._vbat_low_since, 2)
            return replace(health, battery_ok=True)
        return health

    def run(self) -> SessionResult:
        period = self.limits.command_period_s
        ticks, overrun, transitions = 0, 0.0, []
        end_reason = "unknown"
        next_tick = self._clock()
        try:
            while True:
                now = self._clock()
                state = self.coordinator.supervisor.state
                operator, notes = self._operator(now, list(self.io.keys()), state)
                measurement, vision = self.io.measurement()
                telemetry = self.io.telemetry()
                airborne = state in AIRBORNE or state == FlightState.LAND
                health, health_detail = evaluate_health(now, telemetry, self.io.link_lost(),
                                                        self.envelope, self.origin_xy, airborne)
                health = self._debounce_battery(now, health, health_detail, airborne)
                z = telemetry.z_m if telemetry is not None else None
                vehicle = self.shaper.vehicle_status(now, z)
                record = self.coordinator.tick(now, measurement, health, operator, vehicle)
                new_state = FlightState(record["state"])
                if new_state != state:
                    transitions.append({"time_s": now, "from": state.value, "to": new_state.value,
                                        "reason": record["reason"]})
                    self._status(f"{state.value} -> {new_state.value} ({record['reason']})")
                    if new_state == FlightState.READY and telemetry is not None \
                            and telemetry.x_m is not None and telemetry.y_m is not None:
                        self.origin_xy = (telemetry.x_m, telemetry.y_m)
                        self.shaper.set_reference(self.origin_xy)
                    if new_state == FlightState.TAKEOFF:
                        self._takeoff_since = self._airborne_since = now
                    if new_state == FlightState.DISARMED:
                        self._takeoff_since = self._airborne_since = None
                        self.origin_xy = None
                setpoint = self.sink.last if record["command"] != "none" else None
                if setpoint is not None and setpoint.kind == "stop":
                    self._last_stop_s = now
                elif setpoint is not None:
                    self._last_stop_s = None
                elif self._last_stop_s is not None and now - self._last_stop_s < POST_STOP_STREAM_S:
                    setpoint = Setpoint("stop")
                    self.commander.send(setpoint)
                self._log({**record, "notes": notes, "vision": vision, "health_detail": health_detail,
                           "telemetry": asdict(telemetry) if telemetry else None,
                           "setpoint": asdict(setpoint) if setpoint else None})
                ticks += 1
                if new_state == FlightState.ABORT:
                    self._stop()
                    end_reason = "abort:" + record["reason"]
                    break
                if self._quit and new_state == FlightState.DISARMED and self._last_stop_s is None:
                    end_reason = "operator_quit"
                    break
                if self._last_stop_s is not None and now - self._last_stop_s >= POST_STOP_STREAM_S:
                    self._last_stop_s = None
                if self.max_ticks is not None and ticks >= self.max_ticks:
                    end_reason = "max_ticks"
                    break
                next_tick += period
                delay = next_tick - self._clock()
                if delay < 0:
                    overrun = max(overrun, -delay)
                    next_tick = self._clock()
                else:
                    self._sleep(delay)
        except KeyboardInterrupt:
            self._stop()
            end_reason = "abort:keyboard_interrupt"
        except BaseException:
            self._stop()
            raise
        final = self.coordinator.supervisor.state.value
        if end_reason == "abort:keyboard_interrupt":
            final = FlightState.ABORT.value
        return SessionResult(end_reason, final, ticks, overrun, transitions)
