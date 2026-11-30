"""Flight state supervisor (plan job F03). Pure: time and inputs are passed in.

DISARMED -> READY -> TAKEOFF -> HOLD -> TRACK -> LAND -> DISARMED, with ABORT from any
state. TRACK requires an explicit operator enable plus continuously fresh valid
measurements; a lost target never auto-resumes tracking.

Once TRACK has been entered, HOLD stays vision-supervised ("engaged") for the rest of
the flight: any unacceptable measurement starts the landing timer, and only
``reacquire_s`` of continuously acceptable measurements cancels it. The operator can
disengage only while the measurement is acceptable. Observation-only hovers that
never entered TRACK do not land on target loss.

With ``track_dropout_s > 0``, TRACK rides through short measurement gaps (the
controller commands zero translation meanwhile); the landing timer still counts from
the first unacceptable measurement.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum

from .controller import ControlLimits


class FlightState(str, Enum):
    DISARMED = "DISARMED"
    READY = "READY"
    TAKEOFF = "TAKEOFF"
    HOLD = "HOLD"
    TRACK = "TRACK"
    LAND = "LAND"
    ABORT = "ABORT"


AIRBORNE = {FlightState.TAKEOFF, FlightState.HOLD, FlightState.TRACK}

# Command intent per state; the command adapter maps these to one verified firmware path.
COMMAND = {FlightState.DISARMED: "none", FlightState.READY: "none",
           FlightState.TAKEOFF: "takeoff", FlightState.HOLD: "hold",
           FlightState.TRACK: "velocity", FlightState.LAND: "land", FlightState.ABORT: "stop"}


@dataclass(frozen=True)
class Health:
    link_ok: bool
    positioning_ok: bool
    battery_ok: bool
    in_boundary: bool
    firmware_ok: bool = True  # Crazyflie supervisor not locked/crashed/tumbled

    def faults(self) -> list[str]:
        return [name for name, ok in (("link_lost", self.link_ok),
                                      ("positioning_invalid", self.positioning_ok),
                                      ("battery_low", self.battery_ok),
                                      ("boundary_violation", self.in_boundary),
                                      ("firmware_locked", self.firmware_ok)) if not ok]


@dataclass(frozen=True)
class OperatorInput:
    """One-shot requests for this tick; they are not latched."""
    arm: bool = False
    disarm: bool = False
    takeoff: bool = False
    enable_tracking: bool = False
    disable_tracking: bool = False
    land: bool = False
    abort: bool = False


@dataclass(frozen=True)
class VehicleStatus:
    at_hover: bool = False
    landed: bool = True


@dataclass(frozen=True)
class Decision:
    state: FlightState
    previous: FlightState
    reason: str
    command: str

    @property
    def changed(self) -> bool:
        return self.state != self.previous


class Supervisor:
    def __init__(self, limits: ControlLimits):
        self.limits = limits
        self.state = FlightState.DISARMED
        self._fresh_since: float | None = None
        self._loss_since: float | None = None
        self._engaged = False
        self._dropout_since: float | None = None
        self._last_time: float | None = None

    def _go(self, state: FlightState, reason: str) -> Decision:
        previous, self.state = self.state, state
        if state == FlightState.TRACK:
            self._engaged = True
        else:
            self._dropout_since = None
            if state != FlightState.HOLD:
                self._loss_since = None
                self._engaged = False
        return Decision(state, previous, reason, COMMAND[state])

    def step(self, now_s: float, health: Health, operator: OperatorInput,
             vehicle: VehicleStatus, tracking_ready: bool) -> Decision:
        """``tracking_ready``: the current measurement is valid, fresh, in envelope,
        and the mount is verified."""
        if self._last_time is not None and now_s < self._last_time:
            raise ValueError("Supervisor time must be monotonic")
        self._last_time = now_s
        if tracking_ready:
            if self._fresh_since is None:
                self._fresh_since = now_s
        else:
            self._fresh_since = None
        state, faults = self.state, health.faults()

        if operator.abort:
            return self._go(FlightState.ABORT, "operator_abort")
        if state == FlightState.ABORT:
            if vehicle.landed and operator.disarm:
                return self._go(FlightState.DISARMED, "abort_cleared")
            return self._go(state, "aborted")
        if state in AIRBORNE and faults:
            # With link_lost, host commands cannot arrive; installed firmware behavior governs.
            return self._go(FlightState.LAND, "fault:" + ",".join(faults))
        if state == FlightState.LAND:
            if vehicle.landed:
                return self._go(FlightState.DISARMED, "landed")
            return self._go(state, "landing")
        if state == FlightState.DISARMED:
            if operator.arm:
                if faults:
                    return self._go(state, "arm_refused:" + ",".join(faults))
                if not vehicle.landed:
                    return self._go(state, "arm_refused:not_landed")
                return self._go(FlightState.READY, "armed")
            return self._go(state, "idle")
        if state == FlightState.READY:
            if operator.disarm:
                return self._go(FlightState.DISARMED, "disarmed")
            if faults:
                return self._go(FlightState.DISARMED, "fault:" + ",".join(faults))
            if operator.takeoff:
                return self._go(FlightState.TAKEOFF, "takeoff_requested")
            return self._go(state, "ready")
        if operator.land:
            return self._go(FlightState.LAND, "operator_land")
        if state == FlightState.TAKEOFF:
            if vehicle.at_hover:
                return self._go(FlightState.HOLD, "takeoff_complete")
            return self._go(state, "taking_off")
        if state == FlightState.TRACK:
            if not tracking_ready:
                since = now_s if self._dropout_since is None else self._dropout_since
                if now_s - since < self.limits.track_dropout_s and not operator.disable_tracking:
                    self._dropout_since = since
                    return self._go(state, "vision_dropout")
                self._loss_since = since
                return self._go(FlightState.HOLD, "vision_lost")
            self._dropout_since = None
            if operator.disable_tracking:
                self._engaged = False
                return self._go(FlightState.HOLD, "operator_disable_tracking")
            return self._go(state, "tracking")
        # HOLD
        if self._engaged and not tracking_ready and self._loss_since is None:
            self._loss_since = now_s
        if self._loss_since is not None:
            if now_s - self._loss_since >= self.limits.vision_loss_land_s:
                return self._go(FlightState.LAND, "vision_loss_timeout")
            if (self._fresh_since is not None
                    and now_s - self._fresh_since >= self.limits.reacquire_s):
                self._loss_since = None
                return self._go(state, "vision_recovered_hold")
            return self._go(state, "vision_lost_hold")
        if self._engaged and operator.disable_tracking:
            self._engaged = False
            return self._go(state, "operator_disengage_vision")
        if operator.enable_tracking:
            if (self._fresh_since is not None
                    and now_s - self._fresh_since >= self.limits.reacquire_s):
                return self._go(FlightState.TRACK, "operator_enable_tracking")
            return self._go(state, "enable_refused:measurement_not_continuously_fresh")
        return self._go(state, "holding")
