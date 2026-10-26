"""Live latest-frame processing and freshness classification (C01).

Measurement age is an *upper bound* on time since capture. Host receive time alone is
not enough: without a verified capture-clock mapping or a measured capture-to-receive
bound, age is unknown and the measurement is classified as stale.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
import threading
import time
from typing import Callable

import numpy as np

from ..acquisition.latest import LatestFrameSlot
from ..acquisition.recording import FrameMetadata
from .pipeline import Estimate

HOST_CLOCK = "host_monotonic"


@dataclass(frozen=True)
class ClockMapping:
    """host_monotonic_ns = capture_timestamp_ns + offset_ns, within ±uncertainty_ns."""
    capture_clock: str
    offset_ns: int
    uncertainty_ns: int
    provenance: str

    def __post_init__(self) -> None:
        if not self.capture_clock or self.capture_clock == "unknown":
            raise ValueError("A clock mapping needs a named capture clock")
        if type(self.offset_ns) is not int or type(self.uncertainty_ns) is not int:
            raise ValueError("Clock offsets must be integer nanoseconds")
        if self.uncertainty_ns < 0:
            raise ValueError("uncertainty_ns must be nonnegative")
        if not self.provenance.strip():
            raise ValueError("Clock mapping provenance is required")


@dataclass(frozen=True)
class AgePolicy:
    max_age_ns: int = 250_000_000
    clock_mapping: ClockMapping | None = None
    # Measured conservative upper bound on capture-to-host-receive delay (C02).
    receive_delay_bound_ns: int | None = None

    def __post_init__(self) -> None:
        if type(self.max_age_ns) is not int or self.max_age_ns <= 0:
            raise ValueError("max_age_ns must be a positive integer")
        if self.receive_delay_bound_ns is not None and (
                type(self.receive_delay_bound_ns) is not int or self.receive_delay_bound_ns < 0):
            raise ValueError("receive_delay_bound_ns must be a nonnegative integer")


@dataclass(frozen=True)
class Age:
    upper_bound_ns: int | None
    basis: str  # mapped_capture_clock | receive_plus_bound | unknown | clock_error


def measurement_age(metadata: FrameMetadata, now_ns: int, policy: AgePolicy) -> Age:
    mapping = policy.clock_mapping
    if (mapping is not None and metadata.capture_timestamp_ns is not None
            and metadata.capture_clock == mapping.capture_clock):
        captured = metadata.capture_timestamp_ns + mapping.offset_ns
        age = now_ns - captured + mapping.uncertainty_ns
        return Age(age, "mapped_capture_clock") if now_ns - captured >= -mapping.uncertainty_ns \
            else Age(None, "clock_error")
    if metadata.receive_clock == HOST_CLOCK and policy.receive_delay_bound_ns is not None:
        if metadata.receive_timestamp_ns > now_ns:
            return Age(None, "clock_error")
        return Age(now_ns - metadata.receive_timestamp_ns + policy.receive_delay_bound_ns,
                   "receive_plus_bound")
    return Age(None, "unknown")


def classify(valid: bool, age: Age, policy: AgePolicy) -> str:
    """'stale' dominates: an old valid estimate is never shown or used as valid."""
    if age.upper_bound_ns is None or age.upper_bound_ns > policy.max_age_ns:
        return "stale"
    return "valid" if valid else "invalid"


@dataclass(frozen=True)
class LiveResult:
    metadata: FrameMetadata
    estimate: Estimate
    processing_started_ns: int
    processing_finished_ns: int


@dataclass(frozen=True)
class LiveStatus:
    state: str  # valid | invalid | stale | no_data
    reason: str
    frame_id: int | None
    age_ns: int | None
    age_basis: str
    depth_m: float | None
    range_m: float | None
    translation_m: list[float] | None
    counters: dict

    def to_dict(self) -> dict:
        return asdict(self)


class LiveRangingWorker:
    """Processes only the newest frame; a slow detector skips frames instead of queueing."""

    def __init__(self, slot: LatestFrameSlot, estimate: Callable[[np.ndarray], Estimate],
                 policy: AgePolicy, clock_ns: Callable[[], int] = time.monotonic_ns):
        self.slot, self._estimate, self.policy, self._clock = slot, estimate, policy, clock_ns
        self._lock = threading.Lock()
        self._latest: LiveResult | None = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.processed = self.errors = 0
        self.out_of_order = 0
        self._last_frame_id: int | None = None
        self._processing_ns: list[int] = []

    def process_one(self, timeout: float | None = 0.1) -> bool:
        frame = self.slot.get(timeout)
        if frame is None:
            return False
        started = self._clock()
        try:
            estimate = self._estimate(frame.image)
        except Exception:  # noqa: BLE001 - any detector failure must surface as invalid, not crash supervision
            estimate = Estimate(False, "processing_exception", [])
            with self._lock:
                self.errors += 1
        finished = self._clock()
        result = LiveResult(frame.metadata, estimate, started, finished)
        with self._lock:
            frame_id = frame.metadata.frame_id
            if self._last_frame_id is not None and frame_id <= self._last_frame_id:
                # Never let an older/repeated frame replace a newer result.
                self.out_of_order += 1
            else:
                self._latest, self._last_frame_id = result, frame_id
            self.processed += 1
            self._processing_ns.append(finished - started)
            if len(self._processing_ns) > 1000:
                del self._processing_ns[:500]
        return True

    def run(self) -> None:
        while not self._stop.is_set():
            self.process_one(0.05)

    def start(self) -> None:
        if self._thread is not None:
            raise ValueError("Worker already started")
        self._thread = threading.Thread(target=self.run, name="live-ranging", daemon=True)
        self._thread.start()

    def stop(self, timeout: float = 5.0) -> None:
        self._stop.set()
        self.slot.close()
        if self._thread is not None:
            self._thread.join(timeout)

    def latest(self) -> LiveResult | None:
        with self._lock:
            return self._latest

    def counters(self) -> dict:
        with self._lock:
            times = sorted(self._processing_ns)
            counters = {"processed": self.processed, "errors": self.errors,
                        "out_of_order": self.out_of_order,
                        "processing_p50_ms": times[len(times) // 2] / 1e6 if times else None,
                        "processing_max_ms": times[-1] / 1e6 if times else None}
        return {**self.slot.stats(), **counters}

    def status(self, now_ns: int | None = None) -> LiveStatus:
        now_ns = self._clock() if now_ns is None else now_ns
        result, counters = self.latest(), self.counters()
        if result is None:
            return LiveStatus("no_data", "no_processed_frame", None, None, "unknown",
                              None, None, None, counters)
        age = measurement_age(result.metadata, now_ns, self.policy)
        state = classify(result.estimate.valid, age, self.policy)
        reason = (f"stale_{age.basis}" if age.upper_bound_ns is None else "stale_age") \
            if state == "stale" else result.estimate.reason
        usable = state == "valid"
        e = result.estimate
        return LiveStatus(state, reason, result.metadata.frame_id, age.upper_bound_ns, age.basis,
                          e.depth_m if usable else None, e.range_m if usable else None,
                          e.translation_m if usable else None, counters)


def format_status(status: LiveStatus) -> str:
    age = "unknown" if status.age_ns is None else f"{status.age_ns / 1e6:.0f}ms"
    if status.state == "valid":
        detail = f"Z={status.depth_m:.3f}m R={status.range_m:.3f}m"
    else:
        detail = status.reason
    c = status.counters
    return (f"{status.state.upper():7s} frame={status.frame_id} age={age}({status.age_basis}) "
            f"{detail} | recv={c['received']} proc={c['processed']} "
            f"skipped={c['overwritten']} err={c['errors']}")
