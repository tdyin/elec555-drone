import socket
import struct
import threading

import cv2
import numpy as np
import pytest

from drone_ranging.acquisition.aideck import ProtocolError, StreamClosed, StreamTimeout, record_stream
from drone_ranging.acquisition.recording import Recording
from drone_ranging.acquisition.wifistreamer import WifiImageAssembler, WifiImageStream
from drone_ranging.cli import main

ROUTE, APP = 0x63, 0x05  # GAP8 -> WiFi host, last packet; as captured from the deck on 2026-10-28


def packet(payload, route=ROUTE, function=APP):
    return struct.pack("<HBB", len(payload) + 2, route, function) + payload


def image_packets(image=None, jpeg=None, chunk=1020):
    """Emulate cpx_stream.c: an 11-byte header packet, then exact-size data packets."""
    if jpeg is not None:
        h, w = image.shape
        data, kind = jpeg, 1
    else:
        h, w = image.shape
        data, kind = image.tobytes(), 0
    out = [packet(struct.pack("<BHHBBI", 0xBC, w, h, 1, kind, len(data)))]
    out += [packet(data[i:i + chunk]) for i in range(0, len(data), chunk)]
    return b"".join(out)


def feed_all(assembler, stream):
    results, offset = [], 0
    while offset < len(stream):
        length, route, function = struct.unpack_from("<HBB", stream, offset)
        payload = stream[offset + 4:offset + 2 + length]
        offset += 2 + length
        result = assembler.feed(route, function, payload)
        if result:
            results.append(result)
    return results


def test_assembler_rebuilds_raw_images_and_skips_other_packets():
    image = np.arange(244 * 324, dtype=np.uint32).astype(np.uint8).reshape(244, 324)
    data = image_packets(image)
    console = packet(b"hello", route=0x63, function=0x02)
    first_data = 4 + 11  # end of the header packet
    assembler = WifiImageAssembler()
    results = feed_all(assembler, data[:first_data] + console + data[first_data:] + data)
    assert len(results) == 2 and assembler.non_image_packets == 1
    header, payload = results[0]
    assert header == (324, 244, 1, 0, 324 * 244) and payload == image.tobytes()


@pytest.mark.parametrize("header", [
    struct.pack("<BHHBBI", 0xBD, 4, 4, 1, 0, 16),   # bad magic
    struct.pack("<BHHBBI", 0xBC, 4, 4, 2, 0, 32),   # depth 2
    struct.pack("<BHHBBI", 0xBC, 4, 4, 1, 0, 15),   # raw size mismatch
    struct.pack("<BHHBBI", 0xBC, 4, 4, 1, 7, 16),   # unknown type
    b"\xBC" * 5,                                    # wrong length
])
def test_assembler_rejects_bad_headers(header):
    with pytest.raises(ProtocolError):
        WifiImageAssembler().feed(ROUTE, APP, header)


def test_assembler_rejects_overrun():
    assembler = WifiImageAssembler()
    assembler.feed(ROUTE, APP, struct.pack("<BHHBBI", 0xBC, 4, 4, 1, 0, 16))
    assembler.feed(ROUTE, APP, b"x" * 10)
    with pytest.raises(ProtocolError):
        assembler.feed(ROUTE, APP, b"x" * 7)


class FakeDeck:
    def __init__(self, payload, close_after=True):
        self.client, self.server = socket.socketpair()
        self.payload, self.close_after = payload, close_after

    def connect(self, address, timeout=None):
        threading.Thread(target=self._run, daemon=True).start()
        return self.client

    def _run(self):
        try:
            for i in range(0, len(self.payload), 777):  # arbitrary TCP segmentation
                self.server.sendall(self.payload[i:i + 777])
        except OSError:
            return
        if self.close_after:
            self.server.close()


def frames(n):
    rng = np.random.default_rng(1)
    return [rng.integers(0, 255, (244, 324), dtype=np.uint8) for _ in range(n)]


def test_stream_yields_raw_and_jpeg_frames():
    raw = frames(3)
    smooth = cv2.GaussianBlur(raw[0], (0, 0), 3)
    jpeg = cv2.imencode(".jpg", smooth, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes()
    fake = FakeDeck(b"".join(image_packets(f) for f in raw) + image_packets(smooth, jpeg=jpeg))
    client = WifiImageStream("fake", connect=fake.connect, timeout_s=2)
    got = []
    with pytest.raises(StreamClosed):
        got.extend(client.frames())
    assert [f.metadata.frame_id for f in got] == [0, 1, 2, 3]
    assert all(np.array_equal(f.image, r) for f, r in zip(got, raw))
    assert got[3].metadata.source_encoding == "jpeg"
    assert np.abs(got[3].image.astype(int) - smooth).mean() < 3
    assert got[0].metadata.capture_timestamp_ns is None and got[0].metadata.capture_clock == "unknown"
    assert client.clock_mapping() is None and client.stats()["frames"] == 4


def test_stream_times_out_when_the_deck_stalls():
    fake = FakeDeck(image_packets(frames(1)[0]), close_after=False)
    client = WifiImageStream("fake", connect=fake.connect, timeout_s=0.3)
    got = []
    with pytest.raises(StreamTimeout):
        got.extend(client.frames())
    assert len(got) == 1


def test_record_stream_with_wifi_streamer(tmp_path):
    fake = FakeDeck(b"".join(image_packets(f) for f in frames(6)), close_after=False)
    summary = record_stream(WifiImageStream("fake", connect=fake.connect, timeout_s=2), tmp_path / "rec",
                            max_frames=5)
    assert summary["end_reason"] == "complete" and summary["frames_written"] == 5
    assert summary["capture_interval_ms"] is None and summary["receive_interval_ms"] is not None
    assert "no capture timestamp" in summary["clock_note"]
    recording = Recording(tmp_path / "rec")
    assert len(recording) == 5 and recording.manifest["session"]["source"] == "aideck_wifi_img_streamer"


def test_cli_defaults_to_wifi_streamer(tmp_path, capsys):
    code = main(["aideck-record", "--host", "127.0.0.1", "--port", "1", "--output", str(tmp_path / "r"),
                 "--frames", "2"])
    out = capsys.readouterr().out
    assert code == 4 and "refused" in out and "not detectable" in out


def test_record_stream_recovers_across_sessions(tmp_path):
    decks = iter([FakeDeck(image_packets(frames(1)[0]) * 2, close_after=False),   # freezes after 2
                  FakeDeck(b"garbage!" * 4),                                       # protocol error
                  FakeDeck(b"".join(image_packets(f) for f in frames(5)), close_after=False)])
    recoveries = []

    def factory():
        return WifiImageStream("fake", connect=next(decks).connect, timeout_s=0.3)

    summary = record_stream(factory, tmp_path / "rec", max_frames=6, recover=lambda: recoveries.append(1),
                            max_recoveries=3)
    assert summary["end_reason"] == "complete" and summary["frames_written"] == 6
    assert len(recoveries) == 2 and summary["recoveries"] == 2
    assert [s["frames"] for s in summary["sessions"]] == [2, 0, 4]
    assert summary["sessions"][0]["end_reason"].startswith("StreamTimeout")
    assert summary["sessions"][1]["end_reason"].startswith("ProtocolError")
    recording = Recording(tmp_path / "rec")
    metas = [f.metadata for f in recording]
    assert [m.frame_id for m in metas] == list(range(6))
    assert [m.camera_settings["session"] for m in metas] == [0, 0, 2, 2, 2, 2]


def test_record_stream_stops_when_recoveries_run_out_or_fail(tmp_path):
    def frozen():
        return WifiImageStream("fake", connect=FakeDeck(image_packets(frames(1)[0]), close_after=False).connect,
                               timeout_s=0.2)

    summary = record_stream(frozen, tmp_path / "a", max_frames=10, recover=lambda: None, max_recoveries=1)
    assert summary["frames_written"] == 2 and len(summary["sessions"]) == 2
    assert summary["end_reason"].startswith("StreamTimeout")

    def broken():
        raise TimeoutError("deck not reachable")
    summary = record_stream(frozen, tmp_path / "b", max_frames=10, recover=broken, max_recoveries=3)
    assert summary["frames_written"] == 1 and summary["end_reason"].startswith("recovery failed")
    assert summary["sessions"][0]["recovery"]["ok"] is False
    assert len(Recording(tmp_path / "b")) == 1

    with pytest.raises(ValueError):
        record_stream(frozen(), tmp_path / "c", max_frames=1, recover=lambda: None, max_recoveries=1)


def test_power_cycle_recovery_rejoins_and_waits_for_ping():
    from subprocess import CompletedProcess
    from drone_ranging.hardware.aideck_recovery import PowerCycleRecovery
    calls, now = [], [0.0]
    pings = iter([1, 1, 0])

    def run(args, **kwargs):
        calls.append(args[0])
        code = next(pings) if args[0] == "ping" else 0
        return CompletedProcess(args, code)

    def sleep(s):
        now[0] += s
    cycled = []
    recovery = PowerCycleRecovery("radio://x", "192.168.4.1", wifi_connection="deck", power_cycle=cycled.append,
                                  run=run, sleep=sleep, clock=lambda: now[0])
    recovery()
    assert cycled == ["radio://x"] and calls == ["nmcli", "ping"] * 3 and now[0] == 20 + 3 + 3

    never = PowerCycleRecovery("radio://x", "h", power_cycle=lambda uri: None, reachable_timeout_s=10,
                               run=lambda args, **k: CompletedProcess(args, 1), sleep=sleep, clock=lambda: now[0])
    with pytest.raises(TimeoutError):
        never()
