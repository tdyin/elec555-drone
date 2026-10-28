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
