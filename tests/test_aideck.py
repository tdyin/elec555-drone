import socket
import struct
import threading
import zlib

import numpy as np
import pytest

from drone_ranging.acquisition.aideck import (
    CAPTURE_CLOCK, METADATA, OFFBOARD, AIDeckStream, BufferReassembler, BufferType, ClockOffsetEstimator,
    CPXPacket, FrameSequencer, ProtocolError, StreamClosed, TCPFramer, decode_image, encode_buffer,
    encode_cpx_header, encode_tcp, record_stream)
from drone_ranging.acquisition.recording import Recording
from drone_ranging.jsonio import read_json
from drone_ranging.perception.live import AgePolicy, measurement_age


def image_buffer(frame_id, timestamp_us, image, reply=(0, 0), version=10, bpp=1, fmt=0):
    h, w = image.shape
    fields = [version, w, h, bpp, fmt, frame_id, timestamp_us, 0, 0, *[0] * 9, 0, 0, 0, 0,
              0, 0, b"\0" * 64, reply[0], reply[1], 0, 0.0, 0.0, 0.0, 0.0]
    return METADATA.pack(*fields) + image.tobytes()


def gap_packets(buffer, segment=1000, checksum=True):
    """Emulate nanocockpit/lib/streamer.c: BEGIN then DATA, last packet padded to 4 bytes."""
    crc = (zlib.crc32(buffer) or 0xFFFFFFFF) if checksum else 0
    out, offset = [], 0
    while offset < len(buffer):
        chunk = buffer[offset:offset + segment]
        offset += len(chunk)
        if offset >= len(buffer) and len(chunk) % 4:
            chunk += b"\xAA" * (4 - len(chunk) % 4)
        head = (struct.pack("<BBII2x", 0x10, 0x01, len(buffer), crc) if not out
                else struct.pack("<B3x", 0x11))
        cpx = bytes([0x04 << 3 | 0x03 | 0x40, 0x06])  # GAP -> WIFI_HOST, streamer
        out.append(struct.pack("<H", len(head) + len(chunk)) + cpx + head + chunk)
    return b"".join(out)


def test_cpx_header_matches_vendor_bytes():
    assert encode_cpx_header(0x04, 0x03, 0x06) == bytes.fromhex("5c06")


def test_framer_handles_arbitrary_chunking_and_rejects_oversize():
    stream = b"".join(encode_tcp(CPXPacket(4, 3, 6, bytes([i]) * (i + 1))) for i in range(5))
    framer = TCPFramer()
    packets = [p for i in range(0, len(stream), 3) for p in framer.feed(stream[i:i + 3])]
    assert [p.payload for p in packets] == [bytes([i]) * (i + 1) for i in range(5)]
    assert (packets[0].destination, packets[0].source, packets[0].function) == (4, 3, 6)
    with pytest.raises(ProtocolError):
        TCPFramer().feed(struct.pack("<H", 5000) + b"\x5c\x06")
    with pytest.raises(ProtocolError):
        TCPFramer().feed(struct.pack("<H", 1) + b"\x5c\x46" + b"x")


def test_reassembler_rebuilds_vendor_buffers_and_counts_faults():
    image = np.arange(160 * 160, dtype=np.uint8).reshape(160, 160)
    buffer = image_buffer(7, 1000, image)
    framer, reasm = TCPFramer(), BufferReassembler()
    results = [r for p in framer.feed(gap_packets(buffer)) if (r := reasm.feed(p))]
    assert results == [(BufferType.IMAGE, buffer)]
    bad = bytearray(gap_packets(buffer))
    bad[100] ^= 0xFF  # a pixel byte in the BEGIN packet
    assert [r for p in TCPFramer().feed(bytes(bad)) if (r := reasm.feed(p))] == []
    assert reasm.checksum_failures == 1
    assert [r for p in TCPFramer().feed(gap_packets(buffer, checksum=False)) if (r := reasm.feed(p))]
    assert reasm.unchecked == 1
    packets = TCPFramer().feed(gap_packets(buffer))
    assert reasm.feed(packets[1]) is None and reasm.discarded_packets == 1  # DATA without BEGIN
    reasm.feed(packets[0])
    assert reasm.feed(packets[0]) is None and reasm.aborted == 1  # BEGIN interrupts a partial buffer
    assert reasm.feed(CPXPacket(4, 3, 0x02, b"console")) is None and reasm.non_streamer == 1


def test_client_encoder_round_trips_large_buffers():
    payload = bytes(range(256)) * 40
    reasm = BufferReassembler()
    results = [reasm.feed(p) for p in encode_buffer(BufferType.INFERENCE, payload)]
    assert results[-1] == (BufferType.INFERENCE, payload) and all(r is None for r in results[:-1])


def test_decode_image_validates_metadata():
    image = np.full((4, 6), 9, np.uint8)
    meta, decoded = decode_image(image_buffer(3, 55, image, reply=(40, 60)))
    assert (meta.width, meta.height, meta.frame_id, meta.frame_timestamp_us) == (6, 4, 3, 55)
    assert (meta.reply_frame_timestamp_us, meta.reply_recv_timestamp_us) == (40, 60)
    assert np.array_equal(decoded, image) and decoded.flags.writeable
    for kwargs in ({"version": 9}, {"bpp": 2}, {"fmt": 1}):
        with pytest.raises(ProtocolError):
            decode_image(image_buffer(3, 55, image, **kwargs))
    with pytest.raises(ProtocolError):
        decode_image(image_buffer(3, 55, image)[:-1])


def test_sequencer_unwraps_clock_and_counter():
    seq = FrameSequencer()
    start = 2 ** 32 - 20_000
    assert seq.update(start, 254) == (start, 0)
    assert seq.update((start + 16_000) % 2 ** 32, 255) == (start + 16_000, 0)
    assert seq.update((start + 64_000) % 2 ** 32, 2) == (start + 64_000, 2)  # wrapped both, dropped 0 and 1
    assert seq.unwrap_near(10) == 2 ** 32 + 10
    assert seq.update((start + 64_000 + 300 * 16_000) % 2 ** 32, 2)[1] >= 299  # >255 drops: alias flagged
    assert seq.ambiguous_drop_counts == 1
    with pytest.raises(ProtocolError):
        seq.update(5, 3)


def test_clock_estimator_brackets_true_offset():
    true_offset, est = 7_000_000_000_123, ClockOffsetEstimator(window_ns=5_000_000_000, min_pairs=5)
    assert est.mapping(0) is None
    for k in range(50):
        capture_us = 1_000_000 + k * 16_667
        host_rx = capture_us * 1000 + true_offset + 25_000_000      # 25 ms downlink
        est.frame_received(capture_us, host_rx)
        est.reply_sent(capture_us, host_rx + 1_000_000)             # 1 ms host hold
        gap_rx_us = (host_rx + 1_000_000 + 15_000_000 - true_offset) // 1000  # 15 ms uplink
        est.reply_received(capture_us, gap_rx_us)
    mapping = est.mapping(host_rx)
    assert mapping.capture_clock == CAPTURE_CLOCK
    assert abs(mapping.offset_ns - true_offset) <= mapping.uncertainty_ns
    assert mapping.uncertainty_ns < 25_000_000 + 500_000 + 1_000
    assert est.mapping(host_rx + 6_000_000_000) is None  # samples expired


class FakeStreamer:
    """Socketpair-backed AI-deck: sends frames, captures the client's replies."""

    OFFSET_NS, DOWNLINK_NS, UPLINK_US = 3_000_000_000_000, 20_000_000, 30_000

    def __init__(self, frames, *, bidirectional=True, close_after=True):
        self.client_sock, self.server = socket.socketpair()
        self.now_ns = 0
        self.frames, self.bidirectional, self.close_after = frames, bidirectional, close_after
        self.replies, self._framer, self._reasm = [], TCPFramer(), BufferReassembler()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def clock(self):
        """Host monotonic clock that runs at the GAP8 rate, as real hardware does."""
        return self.now_ns

    def connect(self, address, timeout=None):
        self.thread.start()
        return self.client_sock

    def _run(self):
        try:
            self._serve()
        except OSError:
            pass  # the client hung up first

    def _serve(self):
        self.server.settimeout(0.5)
        reply = (0, 0)
        gap_now = 0
        for frame_id, timestamp, image in self.frames:
            gap_now = timestamp
            self.now_ns = timestamp * 1000 + self.OFFSET_NS + self.DOWNLINK_NS
            self.server.sendall(gap_packets(image_buffer(frame_id % 256, timestamp % 2 ** 32, image, reply)))
            try:
                data = self.server.recv(4096)
            except (socket.timeout, OSError):
                data = b""
            for packet in self._framer.feed(data):
                result = self._reasm.feed(packet)
                if result:
                    stats = OFFBOARD.unpack(result[1])
                    self.replies.append(stats)
                    if self.bidirectional:
                        reply = (stats[0], (gap_now + self.UPLINK_US) % 2 ** 32)
        if self.close_after:
            self.server.close()


def frames(n, start_us=500_000, period_us=16_667, skip=()):
    rng = np.random.default_rng(0)
    return [(i, start_us + i * period_us, rng.integers(0, 255, (160, 160), dtype=np.uint8))
            for i in range(n) if i not in skip]


def test_stream_yields_frames_sends_replies_and_maps_clock():
    source = frames(20, skip={5, 6})
    fake = FakeStreamer(source)
    client = AIDeckStream("fake", connect=fake.connect, clock_ns=fake.clock, timeout_s=2)
    got = []
    with pytest.raises(StreamClosed):
        for frame in client.frames():
            got.append(frame)
    assert [f.metadata.frame_id for f in got] == list(range(18))
    assert [f.metadata.source_frame_id for f in got][:6] == [0, 1, 2, 3, 4, 7]
    assert got[5].metadata.dropped_since_previous == 2 and client.dropped_by_camera == 2
    assert np.array_equal(got[0].image, source[0][2])
    assert got[1].metadata.capture_timestamp_ns - got[0].metadata.capture_timestamp_ns == 16_667_000
    assert got[0].metadata.capture_clock == CAPTURE_CLOCK
    assert len(fake.replies) == 18 and fake.replies[0][:2] == (500_000, 0)
    assert client.reply_stats_seen
    mapping = client.clock.mapping(got[-1].metadata.receive_timestamp_ns)
    assert mapping is not None
    assert abs(mapping.offset_ns - FakeStreamer.OFFSET_NS) <= mapping.uncertainty_ns
    assert mapping.uncertainty_ns <= 20_000_000  # (20 ms downlink + 10 ms slack) / 2 + drift
    age = measurement_age(got[-1].metadata, got[-1].metadata.receive_timestamp_ns,
                          AgePolicy(clock_mapping=mapping))
    assert age.basis == "mapped_capture_clock" and age.upper_bound_ns >= 0


def test_stock_streamer_gives_no_clock_mapping():
    fake = FakeStreamer(frames(10), bidirectional=False)
    client = AIDeckStream("fake", connect=fake.connect, clock_ns=fake.clock, timeout_s=2)
    got = []
    with pytest.raises(StreamClosed):
        got.extend(client.frames())
    assert len(got) == 10 and not client.reply_stats_seen
    assert client.clock.mapping(got[-1].metadata.receive_timestamp_ns) is None
    assert measurement_age(got[-1].metadata, got[-1].metadata.receive_timestamp_ns, AgePolicy()).basis == "unknown"


def test_record_stream_writes_replayable_recording(tmp_path):
    fake = FakeStreamer(frames(30), close_after=False)
    summary = record_stream(AIDeckStream("fake", connect=fake.connect, clock_ns=fake.clock, timeout_s=2), tmp_path / "rec",
                            max_frames=12)
    assert summary["end_reason"] == "complete" and summary["frames_written"] == 12
    recording = Recording(tmp_path / "rec")
    assert len(recording) == 12
    assert recording.manifest["session"]["source"] == "aideck_nanocockpit"
    assert read_json(tmp_path / "rec" / "stream_summary.json")["stream"]["frames"] == 12
    assert abs(summary["capture_interval_ms"]["mean"] - 16.667) < 0.01


def test_record_stream_finalizes_frames_received_before_disconnect(tmp_path):
    fake = FakeStreamer(frames(8))
    summary = record_stream(AIDeckStream("fake", connect=fake.connect, clock_ns=fake.clock, timeout_s=2), tmp_path / "rec",
                            max_frames=100)
    assert summary["end_reason"].startswith("StreamClosed") and summary["frames_written"] == 8
    assert len(Recording(tmp_path / "rec")) == 8


def test_record_stream_without_connection_leaves_unfinalized_recording(tmp_path):
    def refuse(address, timeout=None):
        raise ConnectionRefusedError("refused")
    summary = record_stream(AIDeckStream("nowhere", connect=refuse), tmp_path / "rec", max_frames=5)
    assert summary["frames_written"] == 0 and "refused" in summary["end_reason"]
    with pytest.raises(ValueError, match="not finalized"):
        Recording(tmp_path / "rec")
