"""Client for Bitcraze's original AI-deck WiFi image streamer (A05).

Wire format follows aideck-gap8-examples 2026.10.2 ``examples/other/wifi-img-streamer``
(``cpx_stream.c`` and ``opencv-viewer.py``): TCP frames ``[u16 length][CPX route][CPX function]``
where, unlike NanoCockpit, ``length`` counts the two CPX bytes. An image is an 11-byte header packet
(magic 0xBC, u16 width, u16 height, u8 depth, u8 type, u32 size) followed by data packets that
carry exactly ``size`` bytes.

The stream has no frame counter, capture timestamp, or checksum. Camera-side drops are therefore
invisible, capture time is unknown, and age can only come from a measured receive-delay bound.
"""
from __future__ import annotations

import socket
import struct
import time
from typing import Callable, Iterator

import cv2
import numpy as np

from ..perception.live import ClockMapping
from .aideck import ProtocolError, StreamClosed, StreamTimeout
from .recording import Frame, FrameMetadata

TCP_HEADER = struct.Struct("<HBB")    # length (incl. the 2 CPX bytes), route, function
IMAGE_HEADER = struct.Struct("<BHHBBI")
MAGIC = 0xBC
FUNCTION_APP = 0x05
TARGET_GAP8, TARGET_WIFI_HOST = 0x04, 0x03
MAX_PACKET = 4096
RAW, JPEG = 0, 1


class WifiImageAssembler:
    """Turns CPX packets into (header, image bytes). Any inconsistency raises; nothing is guessed."""

    def __init__(self) -> None:
        self._header: tuple[int, int, int, int, int] | None = None
        self._data = bytearray()
        self.images = self.non_image_packets = 0

    def feed(self, route: int, function: int, payload: bytes) -> tuple[tuple, bytes] | None:
        destination, source = route & 7, route >> 3 & 7
        if function != FUNCTION_APP or source != TARGET_GAP8 or destination != TARGET_WIFI_HOST:
            self.non_image_packets += 1
            return None
        if self._header is None:
            if len(payload) != IMAGE_HEADER.size or payload[0] != MAGIC:
                raise ProtocolError(f"Expected a {IMAGE_HEADER.size}-byte image header, got {len(payload)} bytes")
            _, width, height, depth, kind, size = IMAGE_HEADER.unpack(payload)
            if depth != 1 or kind not in (RAW, JPEG):
                raise ProtocolError(f"Unsupported image depth {depth} / type {kind}")
            if width < 2 or height < 2 or size == 0 or (kind == RAW and size != width * height):
                raise ProtocolError(f"Inconsistent image header {width}x{height}, {size} bytes, type {kind}")
            self._header = (width, height, depth, kind, size)
            self._data = bytearray()
            return None
        size = self._header[4]
        if len(self._data) + len(payload) > size:
            raise ProtocolError("Image data overran the size in its header")
        self._data += payload
        if len(self._data) < size:
            return None
        header, data, self._header = self._header, bytes(self._data), None
        self.images += 1
        return header, data


def decode(header: tuple, data: bytes) -> np.ndarray:
    width, height, _, kind, _ = header
    if kind == RAW:
        return np.frombuffer(data, np.uint8).reshape(height, width).copy()
    image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_GRAYSCALE)
    if image is None or image.shape != (height, width):
        raise ProtocolError("JPEG did not decode to the size in its header")
    return image


class WifiImageStream:
    """One TCP session with the original streamer; same interface as ``AIDeckStream``."""

    clock_note = ("The original WiFi streamer sends no capture timestamp; measurement age is unknown "
                  "unless a measured capture-to-receive bound is configured.")

    def __init__(self, host: str = "192.168.4.1", port: int = 5000, *, timeout_s: float = 5.0,
                 clock_ns: Callable[[], int] = time.monotonic_ns,
                 connect: Callable[..., socket.socket] = socket.create_connection) -> None:
        self.host, self.port, self.timeout_s = host, port, timeout_s
        self._clock, self._connect = clock_ns, connect
        self.assembler = WifiImageAssembler()
        self.frames_yielded = self.bytes_received = 0
        self.last_data_ns: int | None = None
        self._socket: socket.socket | None = None

    def session_info(self) -> dict:
        return {"source": "aideck_wifi_img_streamer", "host": self.host, "port": self.port,
                "note": "frame_id is a host sequence; the stream has no camera counter, timestamp, "
                        "or checksum, so camera-side drops are not detectable"}

    def frames(self) -> Iterator[Frame]:
        self._socket = self._connect((self.host, self.port), timeout=self.timeout_s)
        buffer = bytearray()
        try:
            self._socket.settimeout(self.timeout_s)
            while True:
                try:
                    chunk = self._socket.recv(65536)
                except (socket.timeout, TimeoutError) as exc:
                    raise StreamTimeout(f"No data from {self.host}:{self.port} for {self.timeout_s} s") from exc
                if not chunk:
                    raise StreamClosed(f"{self.host}:{self.port} closed the connection")
                self.bytes_received += len(chunk)
                self.last_data_ns = self._clock()
                buffer += chunk
                while len(buffer) >= TCP_HEADER.size:
                    length, route, function = TCP_HEADER.unpack_from(buffer)
                    if length < 2 or length > MAX_PACKET:
                        raise ProtocolError(f"CPX length {length} out of range")
                    end = TCP_HEADER.size + length - 2
                    if len(buffer) < end:
                        break
                    payload = bytes(buffer[TCP_HEADER.size:end])
                    del buffer[:end]
                    result = self.assembler.feed(route, function, payload)
                    if result is not None:
                        yield self._frame(*result)
        finally:
            self.close()

    def _frame(self, header: tuple, data: bytes) -> Frame:
        received = self._clock()
        image = decode(header, data)
        width, height, _, kind, size = header
        metadata = FrameMetadata(
            frame_id=self.frames_yielded, receive_timestamp_ns=received,
            source_encoding="gray8" if kind == RAW else "jpeg",
            camera_settings={"width": width, "height": height, "stream": "wifi-img-streamer",
                             "encoded_bytes": size})
        self.frames_yielded += 1
        return Frame(image, metadata)

    def clock_mapping(self) -> ClockMapping | None:
        return None

    def stats(self) -> dict:
        return {"frames": self.frames_yielded, "bytes_received": self.bytes_received,
                "non_image_packets": self.assembler.non_image_packets,
                "unchecked_buffers": self.frames_yielded}

    def close(self) -> None:
        if self._socket is not None:
            self._socket.close()
            self._socket = None
