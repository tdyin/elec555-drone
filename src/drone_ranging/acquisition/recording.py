"""A finalized manifest + checksummed PNGs. An interrupted writer is not replayable."""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
import hashlib
from pathlib import Path
from typing import Iterator

import cv2
import numpy as np

from ..config import _integer
from ..jsonio import dumps, loads, read_json, write_json


@dataclass(frozen=True)
class FrameMetadata:
    frame_id: int
    receive_timestamp_ns: int
    capture_timestamp_ns: int | None = None
    capture_clock: str = "unknown"
    receive_clock: str = "host_monotonic"
    clock_uncertainty_ns: int | None = None
    source_frame_id: int | None = None
    dropped_since_previous: int = 0
    source_encoding: str = "gray8"
    camera_settings: dict = field(default_factory=dict)
    placement_id: str | None = None
    reference_depth_m: float | None = None

    def __post_init__(self) -> None:
        for name in ("frame_id", "receive_timestamp_ns", "dropped_since_previous"):
            _integer(getattr(self, name), name)
        for name in ("capture_timestamp_ns", "clock_uncertainty_ns", "source_frame_id"):
            if getattr(self, name) is not None:
                _integer(getattr(self, name), name)
        for name in ("capture_clock", "receive_clock", "source_encoding"):
            if not isinstance(getattr(self, name), str) or not getattr(self, name):
                raise ValueError(f"{name} is required")
        if self.capture_timestamp_ns is None and self.capture_clock != "unknown":
            raise ValueError("A named capture clock requires a capture timestamp")
        if self.placement_id is not None and (
            not isinstance(self.placement_id, str) or not self.placement_id
        ):
            raise ValueError("placement_id must be a nonempty string")
        if self.reference_depth_m is not None and (
            not np.isfinite(self.reference_depth_m) or self.reference_depth_m <= 0
        ):
            raise ValueError("reference_depth_m must be finite and positive")
        if not isinstance(self.camera_settings, dict):
            raise ValueError("camera_settings must be a JSON object")
        dumps(asdict(self))  # Reject non-JSON/nonfinite nested camera settings too.


@dataclass(frozen=True)
class Frame:
    image: np.ndarray
    metadata: FrameMetadata


def validate_image(image: np.ndarray) -> None:
    if not isinstance(image, np.ndarray) or image.dtype != np.uint8 or image.ndim != 2:
        raise ValueError("Expected a grayscale uint8 HxW image")
    if min(image.shape) < 2:
        raise ValueError("Image must be at least 2x2")


class RecordingWriter:
    """Append decoded grayscale frames; retain original stream metadata explicitly."""

    def __init__(self, directory: str | Path, session: dict):
        if not isinstance(session, dict):
            raise ValueError("session must be a JSON object")
        dumps(session)
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        (self.directory / "frames").mkdir()
        self._manifest = {"schema_version": 1, "complete": False,
                          "storage_encoding": "png-gray8", "session": session}
        write_json(self.directory / "manifest.json", self._manifest)
        self._stream = (self.directory / "frames.jsonl").open("wb")
        self._hash = hashlib.sha256()
        self._count = 0
        self._ids: set[int] = set()
        self._closed = False

    def append(self, image: np.ndarray, metadata: FrameMetadata) -> None:
        if self._closed:
            raise ValueError("Recording is closed")
        validate_image(image)
        if metadata.frame_id in self._ids:
            raise ValueError(f"Duplicate frame ID: {metadata.frame_id}")
        ok, encoded = cv2.imencode(".png", image)
        if not ok:
            raise ValueError("PNG encoding failed")
        content = encoded.tobytes()
        relative = f"frames/{self._count:08d}.png"
        row = {"metadata": asdict(metadata), "path": relative,
               "width": image.shape[1], "height": image.shape[0],
               "sha256": hashlib.sha256(content).hexdigest()}
        line = (dumps(row) + "\n").encode()
        (self.directory / relative).write_bytes(content)
        self._stream.write(line)
        self._stream.flush()
        self._hash.update(line)
        self._ids.add(metadata.frame_id)
        self._count += 1

    @property
    def frame_count(self) -> int:
        return self._count

    def close(self, *, complete: bool = True) -> None:
        if self._closed:
            return
        self._stream.close()
        self._closed = True
        self._manifest.update(complete=complete, frame_count=self._count,
                              frames_sha256=self._hash.hexdigest())
        temp = self.directory / "manifest.json.tmp"
        write_json(temp, self._manifest)
        temp.replace(self.directory / "manifest.json")

    def __enter__(self) -> RecordingWriter:
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close(complete=exc_type is None)


class Recording:
    def __init__(self, directory: str | Path):
        self.directory = Path(directory)
        try:
            self.manifest = read_json(self.directory / "manifest.json")
            if not isinstance(self.manifest, dict):
                raise ValueError("Recording manifest must be a JSON object")
            if self.manifest.get("schema_version") != 1:
                raise ValueError("Unsupported recording schema")
            if self.manifest.get("complete") is not True:
                raise ValueError("Recording was not finalized")
            if self.manifest.get("storage_encoding") != "png-gray8":
                raise ValueError("Unsupported storage encoding")
            _integer(self.manifest.get("frame_count"), "frame_count")
            if not isinstance(self.manifest.get("session"), dict):
                raise ValueError("Recording session must be a JSON object")
            payload = (self.directory / "frames.jsonl").read_bytes()
            if hashlib.sha256(payload).hexdigest() != self.manifest["frames_sha256"]:
                raise ValueError("Frame index checksum mismatch (possibly truncated)")
            lines = payload.decode().splitlines()
            self._rows = [loads(line) for line in lines]
            if len(self._rows) != self.manifest["frame_count"]:
                raise ValueError("Frame count mismatch")
            ids: set[int] = set()
            for row in self._rows:
                if not isinstance(row, dict):
                    raise ValueError("Each frame index entry must be a JSON object")
                metadata = FrameMetadata(**row["metadata"])
                if metadata.frame_id in ids:
                    raise ValueError("Duplicate frame ID")
                ids.add(metadata.frame_id)
                _integer(row["width"], "width", 2)
                _integer(row["height"], "height", 2)
                self._image_path(row["path"])
        except (OSError, KeyError, TypeError, UnicodeError) as exc:
            raise ValueError(f"Invalid recording {self.directory}: {exc}") from exc

    def _image_path(self, relative: str) -> Path:
        path = (self.directory / relative).resolve()
        if not path.is_relative_to(self.directory.resolve()) or Path(relative).is_absolute():
            raise ValueError("Frame path escapes recording directory")
        return path

    def __len__(self) -> int:
        return len(self._rows)

    def __iter__(self) -> Iterator[Frame]:
        for row in self._rows:
            try:
                content = self._image_path(row["path"]).read_bytes()
            except OSError as exc:
                raise ValueError(f"Cannot read frame {row['path']}") from exc
            if hashlib.sha256(content).hexdigest() != row["sha256"]:
                raise ValueError(f"Image checksum mismatch: {row['path']}")
            image = cv2.imdecode(np.frombuffer(content, np.uint8), cv2.IMREAD_UNCHANGED)
            validate_image(image)
            if image.shape != (row["height"], row["width"]):
                raise ValueError(f"Image dimension mismatch: {row['path']}")
            yield Frame(image, FrameMetadata(**row["metadata"]))
