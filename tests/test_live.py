import threading
import time

import numpy as np
import pytest

from drone_ranging.acquisition.latest import DropCountingQueue, LatestFrameSlot
from drone_ranging.acquisition.recording import Frame, FrameMetadata
from drone_ranging.perception.live import (Age, AgePolicy, ClockMapping, LiveRangingWorker,
                                           classify, format_status, measurement_age)
from drone_ranging.perception.pipeline import Estimate

IMAGE = np.zeros((4, 4), np.uint8)
MS = 1_000_000


def frame(frame_id, receive_ns=0, **kwargs):
    return Frame(IMAGE, FrameMetadata(frame_id=frame_id, receive_timestamp_ns=receive_ns, **kwargs))


def valid_estimate(_image):
    return Estimate(True, "valid", [0], tag_id=0, depth_m=0.75, range_m=0.76,
                    translation_m=[0.01, 0.0, 0.75])


def test_slot_keeps_only_newest_and_counts_overwrites():
    slot = LatestFrameSlot()
    for i in range(5):
        slot.put(frame(i))
    assert slot.pending == 1
    assert slot.get(0).metadata.frame_id == 4
    assert slot.get(0.01) is None
    assert slot.stats() == {"received": 5, "taken": 1, "overwritten": 4, "pending": 0}
    slot.close()
    assert slot.get(None) is None
    with pytest.raises(ValueError):
        slot.put(frame(9))


def test_drop_counting_queue_never_blocks():
    q = DropCountingQueue(2)
    assert q.put(1) and q.put(2) and not q.put(3)
    assert q.dropped == 1 and q.get(0) == 1 and q.get(0) == 2 and q.get(0.01) is None


def test_age_requires_mapping_or_measured_bound():
    meta = FrameMetadata(frame_id=0, receive_timestamp_ns=100 * MS)
    assert measurement_age(meta, 150 * MS, AgePolicy()) == Age(None, "unknown")
    bound = AgePolicy(receive_delay_bound_ns=40 * MS)
    assert measurement_age(meta, 150 * MS, bound) == Age(90 * MS, "receive_plus_bound")
    assert measurement_age(meta, 50 * MS, bound).basis == "clock_error"
    other_clock = FrameMetadata(frame_id=0, receive_timestamp_ns=100 * MS, receive_clock="wall")
    assert measurement_age(other_clock, 150 * MS, bound).basis == "unknown"


def test_age_from_verified_capture_clock_mapping():
    mapping = ClockMapping("aideck", offset_ns=1_000 * MS, uncertainty_ns=5 * MS, provenance="test")
    policy = AgePolicy(clock_mapping=mapping, receive_delay_bound_ns=0)
    meta = FrameMetadata(frame_id=0, receive_timestamp_ns=1_090 * MS,
                         capture_timestamp_ns=50 * MS, capture_clock="aideck")
    assert measurement_age(meta, 1_100 * MS, policy) == Age(55 * MS, "mapped_capture_clock")
    assert measurement_age(meta, 1_040 * MS, policy).basis == "clock_error"
    with pytest.raises(ValueError):
        ClockMapping("unknown", 0, 0, "x")


def test_classify_stale_dominates():
    policy = AgePolicy(max_age_ns=250 * MS)
    assert classify(True, Age(100 * MS, "x"), policy) == "valid"
    assert classify(False, Age(100 * MS, "x"), policy) == "invalid"
    assert classify(True, Age(300 * MS, "x"), policy) == "stale"
    assert classify(True, Age(None, "unknown"), policy) == "stale"


def test_status_distinguishes_valid_invalid_stale_and_hides_stale_depth():
    now = [0]
    slot = LatestFrameSlot()
    policy = AgePolicy(receive_delay_bound_ns=20 * MS)
    results = iter([valid_estimate(None), Estimate(False, "no_tag", [])])
    worker = LiveRangingWorker(slot, lambda image: next(results), policy, lambda: now[0])
    assert worker.status().state == "no_data"
    slot.put(frame(1, receive_ns=0))
    worker.process_one(0)
    now[0] = 50 * MS
    status = worker.status()
    assert status.state == "valid" and status.depth_m == 0.75 and status.age_ns == 70 * MS
    assert "VALID" in format_status(status)
    now[0] = 400 * MS
    stale = worker.status()
    assert stale.state == "stale" and stale.depth_m is None and stale.reason == "stale_age"
    slot.put(frame(2, receive_ns=400 * MS))
    worker.process_one(0)
    invalid = worker.status()
    assert invalid.state == "invalid" and invalid.reason == "no_tag" and invalid.depth_m is None


def test_older_frame_never_replaces_newer_result_and_exceptions_are_invalid():
    slot = LatestFrameSlot()

    def explode(_image):
        raise RuntimeError("detector crashed")

    worker = LiveRangingWorker(slot, valid_estimate, AgePolicy(receive_delay_bound_ns=0), lambda: 0)
    slot.put(frame(5))
    worker.process_one(0)
    slot.put(frame(3))
    worker.process_one(0)
    assert worker.latest().metadata.frame_id == 5 and worker.counters()["out_of_order"] == 1
    worker._estimate = explode
    slot.put(frame(6))
    worker.process_one(0)
    assert worker.latest().estimate.reason == "processing_exception"
    assert worker.status().state == "invalid" and worker.counters()["errors"] == 1


def test_slow_detector_skips_frames_instead_of_queueing():
    slot = LatestFrameSlot()

    def slow(image):
        time.sleep(0.05)
        return valid_estimate(image)

    worker = LiveRangingWorker(slot, slow, AgePolicy(receive_delay_bound_ns=0))
    worker.start()
    max_pending, stop = 0, threading.Event()

    def produce():
        nonlocal max_pending
        i = 0
        while not stop.is_set():
            slot.put(frame(i, receive_ns=time.monotonic_ns()))
            max_pending = max(max_pending, slot.pending)
            i += 1
            time.sleep(0.002)

    producer = threading.Thread(target=produce)
    producer.start()
    time.sleep(1.0)
    stop.set()
    producer.join()
    worker.stop()
    c = worker.counters()
    assert max_pending <= 1
    assert c["processed"] < c["received"] / 3
    assert c["overwritten"] >= c["received"] - c["processed"] - 1
    assert c["out_of_order"] == 0
