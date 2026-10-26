"""Bounded frame hand-off between acquisition, live processing, and recording (C01)."""
from __future__ import annotations

import queue
import threading

from .recording import Frame


class LatestFrameSlot:
    """Single-slot mailbox: a new frame replaces any unprocessed one.

    Live control must use the newest frame, so this never queues more than one image.
    ``overwritten`` counts frames that were received but never processed.
    """

    def __init__(self) -> None:
        self._condition = threading.Condition()
        self._frame: Frame | None = None
        self._closed = False
        self.received = self.overwritten = self.taken = 0

    def put(self, frame: Frame) -> None:
        with self._condition:
            if self._closed:
                raise ValueError("Frame slot is closed")
            if self._frame is not None:
                self.overwritten += 1
            self._frame = frame
            self.received += 1
            self._condition.notify_all()

    def get(self, timeout: float | None = None) -> Frame | None:
        """Return the newest unprocessed frame, or None on timeout/close."""
        with self._condition:
            self._condition.wait_for(lambda: self._frame is not None or self._closed, timeout)
            frame, self._frame = self._frame, None
            if frame is not None:
                self.taken += 1
            return frame

    @property
    def pending(self) -> int:
        with self._condition:
            return int(self._frame is not None)

    def close(self) -> None:
        with self._condition:
            self._closed = True
            self._condition.notify_all()

    def stats(self) -> dict:
        with self._condition:
            return {"received": self.received, "taken": self.taken,
                    "overwritten": self.overwritten, "pending": int(self._frame is not None)}


class DropCountingQueue:
    """Bounded FIFO for recording; never blocks the producer and counts drops."""

    def __init__(self, maxsize: int):
        if type(maxsize) is not int or maxsize < 1:
            raise ValueError("maxsize must be a positive integer")
        self._queue: queue.Queue = queue.Queue(maxsize)
        self._lock = threading.Lock()
        self.dropped = 0

    def put(self, item) -> bool:
        try:
            self._queue.put_nowait(item)
            return True
        except queue.Full:
            with self._lock:
                self.dropped += 1
            return False

    def get(self, timeout: float | None = None):
        try:
            return self._queue.get(timeout=timeout)
        except queue.Empty:
            return None

    def qsize(self) -> int:
        return self._queue.qsize()
