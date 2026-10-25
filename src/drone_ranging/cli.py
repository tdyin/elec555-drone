from __future__ import annotations

import argparse
from dataclasses import asdict
from importlib.metadata import version
from pathlib import Path
import sys
import time

import cv2

from .acquisition.recording import FrameMetadata, Recording, RecordingWriter
from .config import Calibration, RangingConfig
from .jsonio import dumps, read_json, write_json
from .perception.pipeline import RangingPipeline, overlay
from .reporting import summarize
from .synthetic import create_demo


def replay(recording_path: Path, calibration_path: Path, config_path: Path,
           output: Path, overlays: bool = False) -> dict:
    recording = Recording(recording_path)
    calibration, config = Calibration.load(calibration_path), RangingConfig.load(config_path)
    pipeline = RangingPipeline(calibration, config)
    output.mkdir(parents=True, exist_ok=False)
    incomplete = output / "INCOMPLETE"
    incomplete.write_text("Replay has not finished; do not treat partial results as a complete run.\n")
    if overlays:
        (output / "overlays").mkdir()
    records = []
    started = time.perf_counter()
    with (output / "estimates.jsonl").open("w") as stream:
        for frame in recording:
            record = pipeline.process(frame)
            stream.write(dumps(record) + "\n")
            records.append(record)
            if overlays:
                path = output / "overlays" / f"{frame.metadata.frame_id:08d}.png"
                if not cv2.imwrite(str(path), overlay(frame.image, record["estimate"])):
                    raise ValueError(f"Could not write {path}")
    summary = summarize(records, config.tag_id)
    summary["provenance"] = {"calibration": asdict(calibration), "ranging": asdict(config),
                             "calibration_id": calibration.config_id, "config_id": config.config_id,
                             "recording": recording.manifest,
                             "versions": {package: version(package) for package in
                                          ("elec555-drone", "numpy", "opencv-python-headless", "pupil-apriltags")}}
    write_json(output / "summary.json", summary)
    write_json(output / "runtime.json", {"elapsed_s": time.perf_counter() - started,
                "note": "Offline runtime includes file I/O and optional overlays; not camera latency."})
    incomplete.unlink()
    return summary


def import_images(images: Path, output: Path, fps: float, settings: dict) -> int:
    if not 0 < fps < float("inf"):
        raise ValueError("fps must be finite and positive")
    paths = sorted(p for p in images.iterdir() if p.suffix.lower() in (".png", ".jpg", ".jpeg", ".bmp"))
    if not paths:
        raise ValueError("No supported images found")
    with RecordingWriter(output, {"kind": "image_import", "source_directory": str(images.resolve()),
                         "timing": "synthetic receive timeline; capture timestamps unknown", "fps": fps}) as writer:
        for index, path in enumerate(paths):
            image = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
            if image is None:
                raise ValueError(f"Cannot decode {path}")
            if image.ndim == 3:
                image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY if image.shape[2] == 3 else cv2.COLOR_BGRA2GRAY)
            writer.append(image, FrameMetadata(frame_id=index, receive_timestamp_ns=round(index * 1e9 / fps),
                          receive_clock="synthetic_import", source_encoding=path.suffix.lower()[1:],
                          camera_settings={**settings, "import_filename": path.name}))
    return len(paths)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Offline AprilTag recording and ranging; no flight control")
    commands = parser.add_subparsers(dest="command", required=True)
    demo = commands.add_parser("demo", help="Generate synthetic images, run the real detector, and save results")
    demo.add_argument("--output", type=Path, required=True, help="New directory")
    demo.add_argument("--frames", type=int, default=300)
    run = commands.add_parser("replay", help="Process a finalized recording without a drone")
    run.add_argument("recording", type=Path)
    run.add_argument("--calibration", type=Path, required=True)
    run.add_argument("--config", type=Path, required=True)
    run.add_argument("--output", type=Path, required=True, help="New directory")
    run.add_argument("--overlays", action="store_true")
    record = commands.add_parser("record-images", help="Import sorted image files; timing is explicitly synthetic")
    record.add_argument("images", type=Path)
    record.add_argument("--output", type=Path, required=True)
    record.add_argument("--fps", type=float, default=20)
    record.add_argument("--settings", type=Path, help="JSON object with camera settings")
    args = parser.parse_args(argv)
    try:
        if args.command == "demo":
            root = create_demo(args.output, args.frames)
            summary = replay(root / "recording", root / "calibration.json", root / "ranging.json",
                             root / "results", overlays=True)
        elif args.command == "replay":
            summary = replay(args.recording, args.calibration, args.config, args.output, args.overlays)
        else:
            settings = read_json(args.settings) if args.settings else {}
            if not isinstance(settings, dict):
                raise ValueError("Settings must be a JSON object")
            count = import_images(args.images, args.output, args.fps, settings)
            print(f"Recorded {count} frames to {args.output}")
            return 0
        pooled = summary["pooled_frames"]
        print(f"Replayed {pooled['frames']} frames; {pooled['valid_frames']} valid.")
        print(f"Results: {args.output.resolve()}")
        print("Offline/synthetic results do not validate hardware or authorize flight.")
        return 0
    except (OSError, ValueError, TypeError, cv2.error) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
