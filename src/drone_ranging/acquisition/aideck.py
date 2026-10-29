"""AI-deck NanoCockpit streamer client: CPX over TCP to decoded frames (A05/C02).

Wire format follows aideck-gap8-examples 2026.10.2 (``nanocockpit/lib/streamer.h`` and the
``aideck_cpx_streamer`` client): ``[u16 length][2-byte CPX header][payload]`` TCP frames; streamer
payloads are split into BUFFER_BEGIN/BUFFER_DATA packets; an image buffer is 148 bytes of
metadata (version 10) followed by gray8 pixels.

Capture time is the GAP8 end-of-frame timestamp (after readout, so exposure began earlier).
Host-side age needs a GAP8-to-host clock mapping, which this module derives from reply round
trips. The stock streamer is built without ``CPX_SPI_BIDIRECTIONAL``, so replies never reach the
GAP8 and no mapping is produced; measurements then stay "unknown age" (stale) by design.
"""
from __future__ import annotations

from collections import deque
from dataclasses import asdict, dataclass, replace
from datetime import datetime, timezone
from enum import IntEnum
from pathlib import Path
import socket
import struct
import threading
import time
from typing import Callable, Iterator
import zlib

import numpy as np

from ..jsonio import write_json
from ..perception.live import ClockMapping
from .latest import DropCountingQueue
from .recording import Frame, FrameMetadata, RecordingWriter

CPX_VERSION = 0
CPX_TCP_MAX_FRAME_LENGTH = 4092
TCP_HEADER = struct.Struct("<H2s")
CPX_TCP_MTU = CPX_TCP_MAX_FRAME_LENGTH - TCP_HEADER.size
METADATA_VERSION = 10
FORMAT_GRAY_8 = 0
CAPTURE_CLOCK = "aideck_gap8_frame_end_us"
U32 = 2 ** 32


class Target(IntEnum):
    STM32 = 0x01
    ESP32 = 0x02
    WIFI_HOST = 0x03
    GAP = 0x04


class Function(IntEnum):
    STREAMER = 0x06


class Command(IntEnum):
    BUFFER_BEGIN = 0x10
    BUFFER_DATA = 0x11


class BufferType(IntEnum):
    IMAGE = 0x01
    INFERENCE = 0xF0


BEGIN = struct.Struct("<BBII2x")    # command, type, size, checksum, padding
DATA = struct.Struct("<B3x")        # command, padding
METADATA = struct.Struct(
    "<BHHBBBII"     # version, width, height, bpp, format, frame_id, frame_ts_us, state_ts_us
    "I9hi3h"        # STM32 state: timestamp, pos/vel/acc [mm, mm/s, mm/s^2], quat, rates
    "I"             # tof_timestamp
    "B3x64s"        # tof resolution + data
    "II"            # reply_frame_timestamp, reply_recv_timestamp
    "I4f")          # inference
REPLY_FIELDS = slice(8 + 14 + 3, 8 + 14 + 3 + 2)  # after header, 14 state fields, 3 ToF fields
OFFBOARD = struct.Struct("<IBI4f")  # reply stats (frame ts, frame id) + zeroed inference
assert METADATA.size == 148 and OFFBOARD.size == 25 and BEGIN.size == 12 and DATA.size == 4


class ProtocolError(ValueError):
    """The byte stream cannot be parsed; the connection must be dropped."""


class StreamTimeout(TimeoutError):
    pass


class StreamClosed(ConnectionError):
    pass


@dataclass(frozen=True)
class CPXPacket:
    destination: int
    source: int
    function: int
    payload: bytes
    last_packet: bool = True


def encode_cpx_header(destination: int, source: int, function: int, last_packet: bool = True) -> bytes:
    return bytes([(destination & 7) | (source & 7) << 3 | int(last_packet) << 6,
                  (function & 0x3F) | CPX_VERSION << 6])


def encode_tcp(packet: CPXPacket) -> bytes:
    if len(packet.payload) > CPX_TCP_MTU:
        raise ValueError("CPX payload exceeds the TCP MTU")
    header = encode_cpx_header(packet.destination, packet.source, packet.function, packet.last_packet)
    return TCP_HEADER.pack(len(packet.payload), header) + packet.payload


class TCPFramer:
    """Splits the TCP byte stream into CPX packets."""

    def __init__(self) -> None:
        self._buffer = bytearray()

    def feed(self, chunk: bytes) -> list[CPXPacket]:
        self._buffer += chunk
        packets = []
        while len(self._buffer) >= TCP_HEADER.size:
            length, header = TCP_HEADER.unpack_from(self._buffer)
            if length > CPX_TCP_MTU:
                raise ProtocolError(f"CPX length {length} exceeds MTU {CPX_TCP_MTU}")
            if header[1] >> 6 != CPX_VERSION:
                raise ProtocolError(f"Unsupported CPX version {header[1] >> 6}")
            end = TCP_HEADER.size + length
            if len(self._buffer) < end:
                break
            packets.append(CPXPacket(header[0] & 7, header[0] >> 3 & 7, header[1] & 0x3F,
                                     bytes(self._buffer[TCP_HEADER.size:end]), bool(header[0] >> 6 & 1)))
            del self._buffer[:end]
        return packets


def encode_buffer(buffer_type: int, buffer: bytes, destination: int = Target.GAP,
                  source: int = Target.WIFI_HOST) -> list[CPXPacket]:
    """Split a streamer buffer into BUFFER_BEGIN/DATA packets (same scheme as the vendor client)."""
    checksum = zlib.crc32(buffer) or U32 - 1
    packets, sent = [], 0
    while sent < len(buffer) or not packets:
        if not packets:
            head = BEGIN.pack(Command.BUFFER_BEGIN, buffer_type, len(buffer), checksum)
        else:
            head = DATA.pack(Command.BUFFER_DATA)
        segment = buffer[sent:sent + CPX_TCP_MTU - len(head)]
        packets.append(CPXPacket(destination, source, Function.STREAMER, head + segment))
        sent += len(segment)
    return packets


class BufferReassembler:
    """Rebuilds streamer buffers. A broken sequence discards the partial buffer; nothing is guessed."""

    def __init__(self) -> None:
        self._parts: list[bytes] | None = None
        self._type = self._remaining = self._checksum = 0
        self.completed = self.checksum_failures = self.unchecked = 0
        self.aborted = self.discarded_packets = self.non_streamer = 0

    def feed(self, packet: CPXPacket) -> tuple[int, bytes] | None:
        if packet.function != Function.STREAMER:
            self.non_streamer += 1
            return None
        payload = packet.payload
        if not payload:
            self.discarded_packets += 1
            return None
        command = payload[0]
        if command == Command.BUFFER_BEGIN:
            if len(payload) < BEGIN.size:
                raise ProtocolError("Truncated BUFFER_BEGIN")
            if self._parts is not None:
                self.aborted += 1
            _, self._type, self._remaining, self._checksum = BEGIN.unpack_from(payload)
            self._parts = []
            body = payload[BEGIN.size:]
        elif command == Command.BUFFER_DATA and self._parts is not None:
            body = payload[DATA.size:]
        else:
            if self._parts is not None:
                self.aborted += 1
            self._parts = None
            self.discarded_packets += 1
            return None
        # The sender pads the last packet to 4 bytes; ignore anything beyond the declared size.
        chunk = body[:self._remaining]
        self._parts.append(chunk)
        self._remaining -= len(chunk)
        if self._remaining:
            return None
        buffer, self._parts = b"".join(self._parts), None
        if self._checksum == 0:
            self.unchecked += 1
        elif (zlib.crc32(buffer) or U32 - 1) != self._checksum:
            self.checksum_failures += 1
            return None
        self.completed += 1
        return self._type, buffer


@dataclass(frozen=True)
class StreamerMetadata:
    width: int
    height: int
    bpp: int
    pixel_format: int
    frame_id: int
    frame_timestamp_us: int
    state_timestamp_us: int
    reply_frame_timestamp_us: int
    reply_recv_timestamp_us: int


def decode_image(buffer: bytes) -> tuple[StreamerMetadata, np.ndarray]:
    if len(buffer) < METADATA.size:
        raise ProtocolError("Image buffer shorter than its metadata")
    fields = METADATA.unpack_from(buffer)
    version, width, height, bpp, pixel_format, frame_id, frame_ts, state_ts = fields[:8]
    reply_frame_ts, reply_recv_ts = fields[REPLY_FIELDS]
    if version != METADATA_VERSION:
        raise ProtocolError(f"Streamer metadata v{version}; this client supports v{METADATA_VERSION}")
    if bpp != 1 or pixel_format != FORMAT_GRAY_8:
        raise ProtocolError(f"Unsupported pixel format {pixel_format} with {bpp} byte(s) per pixel")
    if width < 2 or height < 2 or len(buffer) - METADATA.size != width * height:
        raise ProtocolError(f"Pixel data ({len(buffer) - METADATA.size} B) does not match {width}x{height}")
    image = np.frombuffer(buffer, np.uint8, offset=METADATA.size).reshape(height, width).copy()
    return StreamerMetadata(width, height, bpp, pixel_format, frame_id, frame_ts, state_ts,
                            reply_frame_ts, reply_recv_ts), image


def _signed_u32(delta: int) -> int:
    delta %= U32
    return delta - U32 if delta >= U32 // 2 else delta


class FrameSequencer:
    """Unwraps the 32-bit GAP8 microsecond clock and the 8-bit camera frame counter."""

    def __init__(self) -> None:
        self._last_raw: int | None = None
        self._last_us = 0
        self._last_id: int | None = None
        self._period_us: int | None = None
        self.clock_resets = self.ambiguous_drop_counts = 0

    def update(self, timestamp_raw: int, frame_id: int) -> tuple[int, int]:
        """Return (unwrapped GAP8 time in µs, frames dropped since the previous one)."""
        if self._last_raw is None:
            self._last_raw, self._last_us, self._last_id = timestamp_raw, timestamp_raw, frame_id
            return timestamp_raw, 0
        step = _signed_u32(timestamp_raw - self._last_raw)
        if step <= 0:
            # GAP8 clock went backwards or stalled: the AI-deck rebooted or the data is corrupt.
            self.clock_resets += 1
            raise ProtocolError("GAP8 frame clock did not advance")
        dropped = (frame_id - self._last_id - 1) % 256
        if self._period_us is None or step < self._period_us:
            self._period_us = step if dropped == 0 else self._period_us
        if self._period_us is not None and step >= 255 * self._period_us:
            self.ambiguous_drop_counts += 1
            dropped = max(dropped, round(step / self._period_us) - 1)
        self._last_raw, self._last_id = timestamp_raw, frame_id
        self._last_us += step
        return self._last_us, dropped

    def unwrap_near(self, timestamp_raw: int) -> int:
        return self._last_us + _signed_u32(timestamp_raw - self._last_raw)


class ClockOffsetEstimator:
    """Bounds offset = host_ns - gap8_us * 1000 from round trips.

    Upper bound: a frame cannot reach the host before it was captured (host_receive - capture).
    Lower bound: the GAP8 cannot receive a reply before the host sent it (host_send - gap_receive).
    Only samples within ``window_ns`` are used, and drift is added to the uncertainty.
    """

    def __init__(self, window_ns: int = 5_000_000_000, drift_ppm: float = 100.0,
                 min_pairs: int = 5) -> None:
        self.window_ns, self.drift_ppm, self.min_pairs = window_ns, drift_ppm, min_pairs
        self._upper: deque[tuple[int, int]] = deque()
        self._lower: deque[tuple[int, int]] = deque()
        self._sent: dict[int, int] = {}
        self.inconsistent = 0

    def frame_received(self, capture_us: int, host_receive_ns: int) -> None:
        self._upper.append((host_receive_ns, host_receive_ns - capture_us * 1000))

    def reply_sent(self, capture_us: int, host_send_ns: int) -> None:
        self._sent[capture_us] = host_send_ns
        if len(self._sent) > 512:
            for key in sorted(self._sent)[:256]:
                del self._sent[key]

    def reply_received(self, capture_us: int, gap_receive_us: int) -> None:
        sent = self._sent.pop(capture_us, None)
        if sent is not None and gap_receive_us >= capture_us:
            self._lower.append((sent, sent - gap_receive_us * 1000))

    def mapping(self, now_ns: int) -> ClockMapping | None:
        for samples in (self._upper, self._lower):
            while samples and samples[0][0] < now_ns - self.window_ns:
                samples.popleft()
        if len(self._lower) < self.min_pairs or not self._upper:
            return None
        upper = min(bound for _, bound in self._upper)
        lower = max(bound for _, bound in self._lower)
        if lower > upper:
            self.inconsistent += 1
            return None
        drift = int(self.window_ns * self.drift_ppm * 1e-6)
        return ClockMapping(CAPTURE_CLOCK, (upper + lower) // 2, (upper - lower + 1) // 2 + drift,
                            f"round-trip bounds over {len(self._lower)} replies in "
                            f"{self.window_ns / 1e9:g} s, +{self.drift_ppm:g} ppm drift")


class AIDeckStream:
    """One TCP session with the streamer. Iterate ``frames()``; reconnecting is the caller's choice.

    Frame IDs are a host sequence for this session; ``source_frame_id`` is the camera's 8-bit
    counter. ``capture_timestamp_ns`` is on the GAP8 clock and only comparable within a session.
    """

    clock_note = ("No GAP8-to-host clock mapping (needs a streamer built with CPX_SPI_BIDIRECTIONAL); "
                  "measurement age is unknown and live results are stale by design.")

    def __init__(self, host: str = "aideck.local", port: int = 5000, *, timeout_s: float = 5.0,
                 send_replies: bool = True, clock_ns: Callable[[], int] = time.monotonic_ns,
                 connect: Callable[..., socket.socket] = socket.create_connection) -> None:
        self.host, self.port, self.timeout_s = host, port, timeout_s
        self.send_replies, self._clock, self._connect = send_replies, clock_ns, connect
        self.framer, self.reassembler = TCPFramer(), BufferReassembler()
        self.sequencer, self.clock = FrameSequencer(), ClockOffsetEstimator()
        self.frames_yielded = self.dropped_by_camera = self.replies_sent = self.bytes_received = 0
        self.reply_stats_seen = False
        self._socket: socket.socket | None = None

    def frames(self) -> Iterator[Frame]:
        self._socket = self._connect((self.host, self.port), timeout=self.timeout_s)
        try:
            try:
                self._socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                pass  # Not a TCP socket (tests); only affects reply latency.
            self._socket.settimeout(self.timeout_s)
            while True:
                try:
                    chunk = self._socket.recv(65536)
                except (socket.timeout, TimeoutError) as exc:
                    raise StreamTimeout(f"No data from {self.host}:{self.port} for {self.timeout_s} s") from exc
                if not chunk:
                    raise StreamClosed(f"{self.host}:{self.port} closed the connection")
                self.bytes_received += len(chunk)
                for packet in self.framer.feed(chunk):
                    result = self.reassembler.feed(packet)
                    if result is not None and result[0] == BufferType.IMAGE:
                        yield self._frame(result[1])
        finally:
            self.close()

    def _frame(self, buffer: bytes) -> Frame:
        received = self._clock()
        meta, image = decode_image(buffer)
        capture_us, dropped = self.sequencer.update(meta.frame_timestamp_us, meta.frame_id)
        self.clock.frame_received(capture_us, received)
        if meta.reply_frame_timestamp_us:
            self.reply_stats_seen = True
            self.clock.reply_received(self.sequencer.unwrap_near(meta.reply_frame_timestamp_us),
                                      self.sequencer.unwrap_near(meta.reply_recv_timestamp_us))
        if self.send_replies and self._socket is not None:
            reply = OFFBOARD.pack(meta.frame_timestamp_us, meta.frame_id, 0, 0.0, 0.0, 0.0, 0.0)
            # Stamp before sending: the deck may receive the reply before sendall returns.
            self.clock.reply_sent(capture_us, self._clock())
            self._socket.sendall(b"".join(encode_tcp(p) for p in encode_buffer(BufferType.INFERENCE, reply)))
            self.replies_sent += 1
        self.dropped_by_camera += dropped
        metadata = FrameMetadata(
            frame_id=self.frames_yielded, receive_timestamp_ns=received,
            capture_timestamp_ns=capture_us * 1000, capture_clock=CAPTURE_CLOCK,
            source_frame_id=meta.frame_id, dropped_since_previous=dropped, source_encoding="gray8",
            camera_settings={"width": meta.width, "height": meta.height, "bpp": meta.bpp,
                             "stream": "nanocockpit", "metadata_version": METADATA_VERSION})
        self.frames_yielded += 1
        return Frame(image, metadata)

    def clock_mapping(self) -> ClockMapping | None:
        return self.clock.mapping(self._clock())

    def stats(self) -> dict:
        r, s = self.reassembler, self.sequencer
        return {"frames": self.frames_yielded, "dropped_by_camera": self.dropped_by_camera,
                "bytes_received": self.bytes_received, "buffers_completed": r.completed,
                "checksum_failures": r.checksum_failures, "unchecked_buffers": r.unchecked,
                "aborted_buffers": r.aborted, "discarded_packets": r.discarded_packets,
                "non_streamer_packets": r.non_streamer, "ambiguous_drop_counts": s.ambiguous_drop_counts,
                "replies_sent": self.replies_sent, "reply_stats_seen": self.reply_stats_seen,
                "clock_inconsistencies": self.clock.inconsistent}

    def session_info(self) -> dict:
        return {"source": "aideck_nanocockpit", "host": self.host, "port": self.port,
                "cpx_version": CPX_VERSION, "metadata_version": METADATA_VERSION,
                "send_replies": self.send_replies,
                "note": "frame_id is a host sequence; source_frame_id is the camera counter; "
                        "dropped_since_previous counts camera-side drops only"}

    def close(self) -> None:
        if self._socket is not None:
            self._socket.close()
            self._socket = None


def record_stream(stream, output: Path, *, max_frames: int | None = None,
                  duration_s: float | None = None, queue_size: int = 64,
                  recover: Callable[[], None] | None = None, max_recoveries: int = 0) -> dict:
    """Record from ``AIDeckStream`` or ``WifiImageStream`` into one recording.

    ``stream`` is a client, or a zero-argument factory returning a new client per session. When a
    session fails (timeout, remote close, protocol error, connection error) and ``recover`` is given,
    it is called and a new session starts, up to ``max_recoveries`` times; this needs a factory.
    Frame IDs stay unique across sessions and ``camera_settings["session"]`` marks each frame's
    session (capture clocks are not comparable across sessions). Disk writes run on a separate
    thread behind a bounded queue whose drops are counted. The recording is finalized with every
    frame that arrived, and ``stream_summary.json`` lists each session and why it ended.
    """
    if max_frames is None and duration_s is None:
        raise ValueError("Give max_frames and/or duration_s")
    factory = stream if callable(stream) and not hasattr(stream, "frames") else None
    if max_recoveries and (recover is None or factory is None):
        raise ValueError("Recovery needs a recover callback and a stream factory")
    current = factory() if factory else stream
    session = {**current.session_info(),
               "started_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
               "recovery": {"enabled": bool(max_recoveries), "max_recoveries": max_recoveries}}
    pending = DropCountingQueue(queue_size)
    stop = threading.Event()
    writer = RecordingWriter(output, session)
    write_error: list[BaseException] = []

    def drain() -> None:
        try:
            while not (stop.is_set() and pending.qsize() == 0):
                frame = pending.get(timeout=0.05)
                if frame is not None:
                    writer.append(frame.image, frame.metadata)
        except BaseException as exc:  # noqa: BLE001 - reported in the summary and re-raised
            write_error.append(exc)

    thread = threading.Thread(target=drain, name="aideck-recorder", daemon=True)
    thread.start()
    started = time.monotonic()
    sessions: list[dict] = []
    captures: list[list[int | None]] = []
    receives: list[list[int]] = []
    total, end_reason, done = 0, "complete", False

    def finished() -> bool:
        return ((max_frames is not None and total >= max_frames)
                or (duration_s is not None and time.monotonic() - started >= duration_s))

    try:
        while True:
            index = len(sessions)
            record = {"index": index, "frames": 0, "end_reason": "complete",
                      "started_s": round(time.monotonic() - started, 3)}
            sessions.append(record)
            captures.append([])
            receives.append([])
            try:
                for frame in current.frames():
                    metadata = replace(frame.metadata, frame_id=total, camera_settings={
                        **frame.metadata.camera_settings, "session": index})
                    pending.put(Frame(frame.image, metadata))
                    total += 1
                    record["frames"] += 1
                    captures[-1].append(metadata.capture_timestamp_ns)
                    receives[-1].append(metadata.receive_timestamp_ns)
                    if write_error:
                        record["end_reason"] = end_reason = "write_error"
                        done = True
                        break
                    if finished():
                        end_reason, done = "complete", True
                        break
            except (StreamTimeout, StreamClosed, ProtocolError, OSError) as exc:
                record["end_reason"] = end_reason = f"{type(exc).__name__}: {exc}"
            finally:
                current.close()
                record["stream"] = current.stats()
            if done or finished():
                if not done:
                    end_reason = "complete"
                break
            if len(sessions) > max_recoveries:
                break
            t0 = time.monotonic()
            try:
                recover()
            except Exception as exc:  # noqa: BLE001 - recorded; the recording still finalizes
                record["recovery"] = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
                end_reason = f"recovery failed: {type(exc).__name__}: {exc}"
                break
            record["recovery"] = {"ok": True, "duration_s": round(time.monotonic() - t0, 1)}
            current = factory()
    except KeyboardInterrupt:
        end_reason = "operator_interrupt"
    finally:
        current.close()
        stop.set()
        thread.join()
        written = writer.frame_count
        writer.close(complete=written > 0 and not write_error)

    def intervals_ms(groups: list[list]) -> dict | None:
        steps = [np.diff(np.array(g, dtype=np.int64)) / 1e6
                 for g in ([v for v in group if v is not None] for group in groups) if len(g) >= 2]
        if not steps:
            return None
        steps = np.concatenate(steps)
        return {"mean": float(steps.mean()), "p95": float(np.percentile(steps, 95)), "max": float(steps.max())}

    mapping = current.clock_mapping()
    summary = {"end_reason": end_reason, "frames_written": written,
               "dropped_by_recorder": pending.dropped, "elapsed_s": time.monotonic() - started,
               "capture_interval_ms": intervals_ms(captures), "receive_interval_ms": intervals_ms(receives),
               "recoveries": sum(1 for s in sessions if s.get("recovery", {}).get("ok")),
               "sessions": sessions,
               "stream": current.stats(),
               "clock_mapping": None if mapping is None else asdict(mapping),
               "clock_note": None if mapping else current.clock_note}
    write_json(output / "stream_summary.json", summary)
    if write_error:
        raise write_error[0]
    return summary
