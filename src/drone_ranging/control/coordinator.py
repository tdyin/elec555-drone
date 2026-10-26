"""Supervisor + controller integration with a pluggable command sink (plan job F04).

The coordinator is driven by its own command cadence. Vision results arrive as
measurements with an age bound; a stalled detector only makes them stale.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Protocol

from . import controller
from .controller import ControlLimits, ControllerState, Measurement
from .mounting import CameraMount
from .supervisor import FlightState, Health, OperatorInput, Supervisor, VehicleStatus


@dataclass(frozen=True)
class FlightCommand:
    time_s: float
    kind: str  # none | takeoff | hold | velocity | land | stop
    velocity_body_mps: tuple[float, float, float] | None = None


class CommandSink(Protocol):
    def send(self, command: FlightCommand) -> None: ...


class MockCommandSink:
    """Records commands; never touches a radio."""

    def __init__(self) -> None:
        self.commands: list[FlightCommand] = []

    def send(self, command: FlightCommand) -> None:
        self.commands.append(command)


class FlightCoordinator:
    def __init__(self, limits: ControlLimits, mount: CameraMount, sink: CommandSink):
        self.limits, self.mount, self.sink = limits, mount, sink
        self.supervisor = Supervisor(limits)
        self.controller_state = ControllerState()
        self._last_time: float | None = None

    def tick(self, now_s: float, measurement: Measurement, health: Health,
             operator: OperatorInput = OperatorInput(),
             vehicle: VehicleStatus = VehicleStatus()) -> dict:
        rejection = controller.assess(measurement, self.limits)
        mount_reason = None
        if not self.mount.verified:
            mount_reason = "mount_unverified"
        else:
            try:
                self.mount.control_axis()
            except ValueError:
                mount_reason = "mount_axis_invalid"
        ready = rejection is None and mount_reason is None
        decision = self.supervisor.step(now_s, health, operator, vehicle, ready)
        dt = self.limits.command_period_s if self._last_time is None else now_s - self._last_time
        self._last_time = now_s

        output, body = None, None
        if decision.state == FlightState.TRACK:
            output, self.controller_state = controller.step(
                measurement, self.controller_state, self.limits, dt)
            body = self.mount.body_velocity(output.velocity_mps)
        else:
            # Leaving TRACK stops translation immediately; the displacement budget persists.
            self.controller_state = ControllerState(0.0, self.controller_state.displacement_m)
        command = FlightCommand(now_s, decision.command, body)
        if command.kind != "none":
            self.sink.send(command)
        return {
            "time_s": now_s, "frame_id": measurement.frame_id,
            "measurement_age_s": measurement.age_s, "measurement_valid": measurement.valid,
            "depth_m": measurement.depth_m, "measurement_rejection": rejection,
            "mount_rejection": mount_reason, "state": decision.state.value,
            "previous_state": decision.previous.value, "reason": decision.reason,
            "health": asdict(health), "operator": asdict(operator),
            "command": command.kind, "velocity_body_mps": list(body) if body else None,
            "requested_mps": output.requested_mps if output else None,
            "bounded_mps": output.velocity_mps if output else None,
            "control_reason": output.reason if output else None,
            "limited_by": output.limited_by if output else [],
            "commanded_displacement_m": self.controller_state.displacement_m,
            "limits_id": self.limits.config_id,
        }
