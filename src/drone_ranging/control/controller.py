"""Bounded single-axis distance controller (plan job F02). Pure and replayable.

Sign convention: ``velocity_mps`` is along the camera optical axis, positive *toward*
the target (reducing depth). Body-frame mapping is separate (see ``mounting``).
Displacement is the integral of *commanded* velocity; it is a command budget, not a
measured vehicle position.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field

import numpy as np

from ..config import _positive
from ..jsonio import identity, read_json

# Initial limits from DEVELOPMENT_PLAN §3. Raising them requires a recorded reason,
# new validation, and a deliberate code change.
PLAN_MAX_SPEED_MPS = 0.10
PLAN_MAX_DISPLACEMENT_M = 0.20
# Raised from 0.25 s on 2026-12-01 (owner decision): C02 measured a 310 ms capture-to-receive
# bound and frames arrive every 140-250 ms, so 0.25 s made every measurement stale. At the
# 0.10 m/s cap, 0.6 s of age is <= 6 cm of motion; delay phase at kp 0.5/s is ~17 deg.
PLAN_MAX_AGE_S = 0.6
MAX_DT_S = 0.5


@dataclass(frozen=True)
class ControlLimits:
    setpoint_m: float = 0.75
    kp_per_s: float = 0.5
    deadband_m: float = 0.05
    max_speed_mps: float = 0.10
    max_accel_mps2: float = 0.2
    max_displacement_m: float = 0.20
    min_depth_m: float = 0.5
    max_depth_m: float = 1.0
    max_bearing_deg: float = 10.0
    max_age_s: float = 0.25
    command_period_s: float = 0.1
    vision_loss_land_s: float = 1.0
    reacquire_s: float = 0.5
    # TRACK tolerates measurement gaps up to this long by commanding zero translation
    # (hover in place) before falling back to HOLD; 0 = any gap leaves TRACK at once.
    track_dropout_s: float = 0.0
    provenance: str = "DEVELOPMENT_PLAN initial limits; acceleration not yet measured"
    schema_version: int = 1

    def __post_init__(self) -> None:
        if self.schema_version != 1:
            raise ValueError("Unsupported control limits schema")
        for name in ("setpoint_m", "kp_per_s", "deadband_m", "max_speed_mps", "max_accel_mps2",
                     "max_displacement_m", "min_depth_m", "max_depth_m", "max_bearing_deg",
                     "max_age_s", "command_period_s", "vision_loss_land_s", "reacquire_s"):
            _positive(getattr(self, name), name)
        if isinstance(self.track_dropout_s, bool) or not np.isfinite(self.track_dropout_s) \
                or not 0 <= self.track_dropout_s < self.vision_loss_land_s:
            raise ValueError("track_dropout_s must be in [0, vision_loss_land_s)")
        if self.max_speed_mps > PLAN_MAX_SPEED_MPS:
            raise ValueError(f"max_speed_mps exceeds plan limit {PLAN_MAX_SPEED_MPS}")
        if self.max_displacement_m > PLAN_MAX_DISPLACEMENT_M:
            raise ValueError(f"max_displacement_m exceeds plan limit {PLAN_MAX_DISPLACEMENT_M}")
        if self.max_age_s > PLAN_MAX_AGE_S:
            raise ValueError(f"max_age_s exceeds plan limit {PLAN_MAX_AGE_S}")
        if not self.min_depth_m < self.setpoint_m < self.max_depth_m:
            raise ValueError("setpoint_m must lie strictly inside the depth envelope")
        if self.max_bearing_deg >= 90:
            raise ValueError("max_bearing_deg must be < 90")
        if self.command_period_s > MAX_DT_S:
            raise ValueError(f"command_period_s must be <= {MAX_DT_S}")
        if not isinstance(self.provenance, str) or not self.provenance.strip():
            raise ValueError("Control limits provenance is required")

    @property
    def config_id(self) -> str:
        return identity(asdict(self))

    @classmethod
    def load(cls, path) -> ControlLimits:
        return cls(**read_json(path))


@dataclass(frozen=True)
class Measurement:
    frame_id: int | None
    valid: bool
    depth_m: float | None = None
    lateral_m: float | None = None  # camera +x of target center
    age_s: float | None = None      # upper bound on time since capture; None = unknown


@dataclass(frozen=True)
class ControllerState:
    velocity_mps: float = 0.0
    displacement_m: float = 0.0


@dataclass(frozen=True)
class ControlOutput:
    velocity_mps: float
    requested_mps: float | None
    error_m: float | None
    reason: str
    limited_by: list[str] = field(default_factory=list)


def assess(measurement: Measurement, limits: ControlLimits) -> str | None:
    """Return a rejection reason, or None if the measurement may drive control."""
    if not measurement.valid:
        return "invalid_measurement"
    if measurement.age_s is None or not np.isfinite(measurement.age_s) or measurement.age_s < 0:
        return "unknown_measurement_age"
    if measurement.age_s > limits.max_age_s:
        return "stale_measurement"
    depth, lateral = measurement.depth_m, measurement.lateral_m
    if depth is None or lateral is None or not np.isfinite([depth, lateral]).all() or depth <= 0:
        return "invalid_measurement"
    if not limits.min_depth_m <= depth <= limits.max_depth_m:
        return "outside_envelope"
    if abs(np.degrees(np.arctan2(lateral, depth))) > limits.max_bearing_deg:
        return "outside_field_of_view"
    return None


def step(measurement: Measurement, state: ControllerState, limits: ControlLimits,
         dt_s: float) -> tuple[ControlOutput, ControllerState]:
    """One control period. Any fault zeroes translation immediately (no ramp)."""
    if isinstance(dt_s, bool) or not np.isfinite(dt_s) or not 0 < dt_s <= MAX_DT_S:
        return ControlOutput(0.0, None, None, "bad_period"), ControllerState(0.0, state.displacement_m)
    rejection = assess(measurement, limits)
    if rejection is not None:
        return ControlOutput(0.0, None, None, rejection), ControllerState(0.0, state.displacement_m)
    error = float(measurement.depth_m - limits.setpoint_m)
    limited: list[str] = []
    if abs(error) <= limits.deadband_m:
        requested, reason = 0.0, "in_deadband"
    else:
        requested, reason = limits.kp_per_s * error, "tracking"
    velocity = float(np.clip(requested, -limits.max_speed_mps, limits.max_speed_mps))
    if velocity != requested:
        limited.append("speed")
    max_change = limits.max_accel_mps2 * dt_s
    bounded = float(np.clip(velocity, state.velocity_mps - max_change, state.velocity_mps + max_change))
    if bounded != velocity:
        limited.append("acceleration")
    velocity = bounded
    budget = limits.max_displacement_m
    displacement = float(np.clip(state.displacement_m + velocity * dt_s, -budget, budget))
    budget_velocity = (displacement - state.displacement_m) / dt_s
    if not np.isclose(budget_velocity, velocity, rtol=0, atol=1e-12):
        limited.append("displacement_budget")
        velocity = budget_velocity
    return (ControlOutput(velocity, requested, error, reason, limited),
            ControllerState(velocity, displacement))
