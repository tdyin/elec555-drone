"""Simulated live stream from a recording, to exercise latest-frame scheduling (C01).

Frames are re-stamped with host receive times at injection. Capture time is unknown,
so age requires an explicitly *assumed* receive-delay bound; results are simulation,
not latency evidence (that is C02).
"""
from __future__ import annotations

from dataclasses import replace
from pathlib import Path
import threading
import time
from typing import Callable, TextIO

from .acquisition.latest import LatestFrameSlot
from .acquisition.recording import Frame, Recording
from .config import Calibration, RangingConfig
from .jsonio import dumps
from .perception.live import AgePolicy, LiveRangingWorker, format_status
from .perception.pipeline import RangingPipeline


def simulate_live(recording_path: Path, calibration_path: Path, config_path: Path, *,
                  fps: float, duration_s: float, detector_delay_s: float = 0.0,
                  assumed_receive_delay_s: float | None = None, status_period_s: float = 0.5,
                  out: TextIO | None = None, log: TextIO | None = None,
                  clock_ns: Callable[[], int] = time.monotonic_ns) -> dict:
    if not 0 < fps <= 1000 or not 0 < duration_s or detector_delay_s < 0 or status_period_s <= 0:
        raise ValueError("fps, duration, delay, and status period must be positive")
    frames = list(Recording(recording_path))
    if not frames:
        raise ValueError("Recording contains no frames")
    pipeline = RangingPipeline(Calibration.load(calibration_path), RangingConfig.load(config_path))

    def estimate(image):
        if detector_delay_s:
            time.sleep(detector_delay_s)
        return pipeline.estimate(image)

    bound = None if assumed_receive_delay_s is None else round(assumed_receive_delay_s * 1e9)
    policy = AgePolicy(receive_delay_bound_ns=bound)
    slot = LatestFrameSlot()
    worker = LiveRangingWorker(slot, estimate, policy, clock_ns)
    stop = threading.Event()
    max_pending = 0

    def produce() -> None:
        nonlocal max_pending
        period, index, next_time = 1.0 / fps, 0, time.monotonic()
        while not stop.is_set():
            source = frames[index % len(frames)]
            metadata = replace(source.metadata, frame_id=index, receive_timestamp_ns=clock_ns(),
                               receive_clock="host_monotonic", capture_timestamp_ns=None,
                               capture_clock="unknown", clock_uncertainty_ns=None)
            try:
                slot.put(Frame(source.image, metadata))
            except ValueError:
                return
            max_pending = max(max_pending, slot.pending)
            index += 1
            next_time += period
            stop.wait(max(0.0, next_time - time.monotonic()))

    producer = threading.Thread(target=produce, name="simulated-receiver", daemon=True)
    started = time.monotonic()
    worker.start()
    producer.start()
    states: dict[str, int] = {}
    try:
        while (elapsed := time.monotonic() - started) < duration_s:
            time.sleep(min(status_period_s, duration_s - elapsed))
            status = worker.status()
            states[status.state] = states.get(status.state, 0) + 1
            if out is not None:
                print(format_status(status), file=out, flush=True)
            if log is not None:
                log.write(dumps({"t_s": time.monotonic() - started, **status.to_dict()}) + "\n")
    finally:
        stop.set()
        producer.join(5)
        worker.stop()
    counters = worker.counters()
    return {"mode": "simulated_live", "control_eligible": False,
            "age_basis": "assumed receive-delay bound" if bound is not None else "unknown (all stale)",
            "fps": fps, "duration_s": duration_s, "detector_delay_s": detector_delay_s,
            "max_pending_frames": max_pending, "status_samples": states, **counters}
