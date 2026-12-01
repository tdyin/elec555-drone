from __future__ import annotations

import argparse
from dataclasses import asdict
from importlib.metadata import version
from pathlib import Path
import sys
import time

import cv2

from .acquisition.recording import FrameMetadata, Recording, RecordingWriter
from .calibration import (CalibrationResult, CalibrationView, CheckerboardSpec,
                          detect_checkerboard, fit_calibration, sharpness, split_validation)
from .config import Calibration, RangingConfig
from .jsonio import dumps, read_json, write_json
from .perception.pipeline import RangingPipeline, overlay
from .reporting import summarize
from .simulate import simulate_live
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


def calibrate(recording_path: Path, spec: CheckerboardSpec, output: Path, *,
              validation_every: int = 5, validation_ids: list[int] | None = None,
              min_training: int = 20, min_validation: int = 5,
              max_validation_rms_px: float = 1.0) -> CalibrationResult:
    recording = Recording(recording_path)
    output.mkdir(parents=True, exist_ok=False)
    incomplete = output / "INCOMPLETE"
    incomplete.write_text("Calibration has not finished; do not use partial results.\n")
    views, undetected, size = [], [], None
    for frame in recording:
        shape = frame.image.shape
        if size is None:
            size = shape
        elif shape != size:
            raise ValueError("All calibration frames must have identical dimensions")
        corners = detect_checkerboard(frame.image, spec)
        if corners is None:
            undetected.append(frame.metadata.frame_id)
        else:
            views.append(CalibrationView(frame.metadata.frame_id, corners, sharpness(frame.image)))
    if size is None:
        raise ValueError("Recording contains no frames")
    if validation_ids is None:
        validation_ids = split_validation([v.view_id for v in views], validation_every)
    source = f"recording frames_sha256 {recording.manifest['frames_sha256']}"
    result = fit_calibration(views, spec, size[1], size[0], validation_ids, source=source,
                             min_training=min_training, min_validation=min_validation,
                             max_validation_rms_px=max_validation_rms_px)
    report = {**result.report, "recording": recording.manifest,
              "frames_total": len(recording), "undetected_frame_ids": undetected,
              "calibration_id": result.calibration.config_id,
              "versions": {p: version(p) for p in ("elec555-drone", "numpy", "opencv-python-headless")}}
    write_json(output / "calibration_report.json", report)
    name = "calibration.json" if result.accepted else "calibration.rejected.json"
    write_json(output / name, asdict(result.calibration))
    incomplete.unlink()
    return result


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
    parser = argparse.ArgumentParser(description="AprilTag recording, calibration, and ranging; no flight I/O")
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
    cal = commands.add_parser("calibrate", help="Fit checkerboard intrinsics with held-out validation (B04)")
    cal.add_argument("recording", type=Path)
    cal.add_argument("--columns", type=int, required=True, help="Inner corners per row")
    cal.add_argument("--rows", type=int, required=True, help="Inner corners per column")
    cal.add_argument("--square-m", type=float, required=True, help="Measured square spacing")
    cal.add_argument("--square-uncertainty-m", type=float)
    cal.add_argument("--output", type=Path, required=True, help="New directory")
    group = cal.add_mutually_exclusive_group()
    group.add_argument("--validation-every", type=int, default=5)
    group.add_argument("--validation-ids", help="Comma-separated frame IDs to hold out")
    cal.add_argument("--min-training", type=int, default=20)
    cal.add_argument("--min-validation", type=int, default=5)
    cal.add_argument("--max-validation-rms-px", type=float, default=1.0)
    live = commands.add_parser("simulate-live",
                               help="Stream a recording through latest-frame processing (C01 simulation)")
    live.add_argument("recording", type=Path)
    live.add_argument("--calibration", type=Path, required=True)
    live.add_argument("--config", type=Path, required=True)
    live.add_argument("--fps", type=float, default=20)
    live.add_argument("--duration-s", type=float, default=30)
    live.add_argument("--detector-delay-ms", type=float, default=0)
    live.add_argument("--assumed-receive-delay-ms", type=float,
                      help="ASSUMED capture-to-receive bound; omit to treat age as unknown (stale)")
    live.add_argument("--log", type=Path, help="New JSONL status log")
    hw = commands.add_parser("hw-check", help="Read-only Crazyflie link/telemetry/reconnect check (A04)")
    hw.add_argument("--uri", default="radio://0/80/2M")
    hw.add_argument("--output", type=Path, required=True, help="New directory")
    hw.add_argument("--duration-s", type=float, default=120)
    hw.add_argument("--period-ms", type=int, default=100)
    hw.add_argument("--reconnects", type=int, default=3)
    hw.add_argument("--expect-decks", help="Comma-separated deck params from the A01 inventory, "
                    "e.g. bcAI,bcFlow2; 'none' for no decks; omit if inventory is unknown")
    hw.add_argument("--power-cycle-first", action="store_true",
                    help="Reboot the STM32 via the radio before connecting (motors stay off)")
    tag = commands.add_parser("print-tag", help="Write a printable vector tag36h11 PDF at exact size (B01)")
    tag.add_argument("--output", type=Path, required=True, help="New PDF file")
    tag.add_argument("--tag-id", type=int, default=0)
    tag.add_argument("--size-mm", type=float, default=100.0, help="Black square edge length")
    tag.add_argument("--paper", choices=["letter", "a4"], default="letter")
    tag.add_argument("--compact", action="store_true",
                     help="Minimal 1-cell white border, no instructions: largest tag per page")
    board = commands.add_parser("print-checkerboard",
                                help="Write a printable checkerboard PDF for calibration (B03)")
    board.add_argument("--output", type=Path, required=True, help="New PDF file")
    board.add_argument("--columns", type=int, default=7, help="Inner corners per row")
    board.add_argument("--rows", type=int, default=5, help="Inner corners per column")
    board.add_argument("--square-mm", type=float, default=25.0)
    board.add_argument("--paper", choices=["letter", "a4"], default="letter")
    stream = commands.add_parser("aideck-record", help="Record frames from the AI-deck camera over WiFi (A05)")
    stream.add_argument("--protocol", choices=["wifi-img-streamer", "nanocockpit"], default="wifi-img-streamer",
                        help="GAP8 app on the deck: Bitcraze's original WiFi image streamer (flashed over the "
                             "radio; default) or the NanoCockpit streamer")
    stream.add_argument("--host", help="AI-deck address (default 192.168.4.1 for wifi-img-streamer, "
                                       "aideck.local for nanocockpit)")
    stream.add_argument("--port", type=int, default=5000)
    stream.add_argument("--output", type=Path, required=True, help="New recording directory")
    stream.add_argument("--frames", type=int, help="Stop after this many frames")
    stream.add_argument("--duration-s", type=float, help="Stop after this many seconds")
    stream.add_argument("--timeout-s", type=float, default=5.0, help="Fail if no data arrives for this long")
    stream.add_argument("--no-replies", action="store_true",
                        help="NanoCockpit only: do not send round-trip replies (disables clock mapping)")
    stream.add_argument("--recover-uri", metavar="URI",
                        help="BENCH ONLY: on a stream freeze, power-cycle the whole Crazyflie over this radio "
                             "URI and reconnect (cuts power; never use in flight)")
    stream.add_argument("--max-recoveries", type=int, default=3, help="With --recover-uri (default 3)")
    stream.add_argument("--wifi-connection", metavar="NAME",
                        help="With --recover-uri: NetworkManager profile to re-join after each power cycle, "
                             "e.g. 'Auto WiFi streaming example'")
    stream.add_argument("--boot-wait-s", type=float, default=20.0,
                        help="With --recover-uri: wait after power cycle before probing (default 20)")
    prev = commands.add_parser("aideck-preview", help="Live camera view in a browser window with "
                               "checkerboard or AprilTag overlay (bench aiming aid)")
    prev.add_argument("--host", default="192.168.4.1")
    prev.add_argument("--port", type=int, default=5000)
    prev.add_argument("--http-port", type=int, default=8000)
    prev.add_argument("--checkerboard", metavar="COLSxROWS", help="Inner corners, e.g. 7x5")
    prev.add_argument("--calibration", type=Path, help="Show AprilTag ranging (needs --config)")
    prev.add_argument("--config", type=Path, default=Path("configs/ranging.json"))
    prev.add_argument("--record", type=Path, help="New recording: detected boards (checkerboard mode) or every processed frame")
    prev.add_argument("--duration-s", type=float)
    prev.add_argument("--recover-uri", metavar="URI", help="BENCH ONLY: power-cycle recovery on freeze")
    prev.add_argument("--wifi-connection", metavar="NAME")
    prev.add_argument("--max-recoveries", type=int, default=5)
    lat = commands.add_parser("aideck-latency", help="Measure an upper bound on camera capture-to-receive "
                              "delay by filming a clock-driven tag on the laptop screen (C02)")
    lat.add_argument("--host", default="192.168.4.1")
    lat.add_argument("--port", type=int, default=5000)
    lat.add_argument("--output", type=Path, required=True, help="New directory")
    lat.add_argument("--duration-s", type=float, default=30.0)
    lat.add_argument("--start-delay-s", type=float, default=15.0, help="Time to go full screen and aim")
    lat.add_argument("--http-port", type=int, default=8001)
    lat.add_argument("--period-ms", type=int, default=50, help="Tag switching period")
    g4 = commands.add_parser("g4-score", help="Score flight logs against gate G4 (camera-measured)")
    g4.add_argument("logs", type=Path, nargs="+")
    fly = commands.add_parser("fly", help="Interactive flight (F05). Run by the operator only, with a spotter")
    fly.add_argument("--uri", default="radio://0/80/2M/E7E7E7E7E7")
    fly.add_argument("--output", type=Path, required=True, help="New directory for the flight log")
    fly.add_argument("--limits", type=Path, default=Path("configs/control.json"))
    fly.add_argument("--mount", type=Path, required=True,
                     help="Camera mount JSON; tracking stays disabled unless it is marked verified (F01)")
    fly.add_argument("--height-m", type=float, default=0.40)
    fly.add_argument("--max-flight-s", type=float, default=90.0)
    fly.add_argument("--fence-m", type=float, default=0.30)
    vision = fly.add_mutually_exclusive_group(required=True)
    vision.add_argument("--no-vision", action="store_true", help="Hover only (G2); tracking impossible")
    vision.add_argument("--calibration", type=Path, help="Camera calibration (JPEG QVGA mode)")
    fly.add_argument("--config", type=Path, default=Path("configs/ranging.json"))
    fly.add_argument("--host", default="192.168.4.1")
    fly.add_argument("--port", type=int, default=5000)
    fly.add_argument("--receive-delay-bound-ms", type=float,
                     help="Measured capture-to-receive bound; required with --calibration")
    fly.add_argument("--view", action="store_true",
                     help="Read-only browser view of camera, tag, and state (keys still go to the terminal)")
    fly.add_argument("--view-port", type=int, default=0, help="0 = pick a free port each run")
    fly.add_argument("--dry-run", action="store_true", help="Connect and run the loop but send no setpoints")
    fly.add_argument("--bench-props-off", action="store_true",
                     help="Props-off bench test: hover check uses the commanded ramp. Never for flight")
    args = parser.parse_args(argv)
    try:
        if args.command == "g4-score":
            from .control.g4 import load_rows, score
            results = {str(d): score(load_rows(d)) for d in args.logs}
            print(dumps(results))
            return 0 if all(r["pass"] for r in results.values()) else 1
        if args.command == "aideck-preview":
            from .acquisition.preview import Annotator, Preview
            from .acquisition.wifistreamer import WifiImageStream
            board = pipeline = None
            if args.checkerboard:
                cols, rows = (int(v) for v in args.checkerboard.lower().split("x"))
                board = CheckerboardSpec(cols, rows, 0.01)
            elif args.calibration:
                pipeline = RangingPipeline(Calibration.load(args.calibration), RangingConfig.load(args.config))
            recover = None
            if args.recover_uri:
                from .hardware.aideck_recovery import PowerCycleRecovery
                recover = PowerCycleRecovery(args.recover_uri, args.host, wifi_connection=args.wifi_connection)
            preview = Preview(lambda: WifiImageStream(args.host, args.port, timeout_s=3.0),
                              Annotator(board, pipeline), port=args.http_port, record=args.record,
                              recover=recover, max_recoveries=args.max_recoveries if recover else 0)
            print(dumps(preview.run(args.duration_s)))
            return 0
        if args.command == "aideck-latency":
            from .acquisition.wifistreamer import WifiImageStream
            from .hardware.latency import measure
            summary = measure(WifiImageStream(args.host, args.port, timeout_s=5.0), args.output,
                              duration_s=args.duration_s, start_delay_s=args.start_delay_s,
                              http_port=args.http_port, period_ms=args.period_ms)
            print(dumps(summary))
            return 0 if summary.get("decoded") else 4
        if args.command == "fly":
            from .control.controller import ControlLimits
            from .control.flight import FlightEnvelope
            from .control.mounting import CameraMount
            from .hardware.flight_io import run_flight
            camera = None
            if args.calibration is not None:
                if args.receive_delay_bound_ms is None:
                    raise ValueError("--receive-delay-bound-ms is required with --calibration")
                camera = {"host": args.host, "port": args.port, "calibration": args.calibration,
                          "config": args.config, "receive_delay_bound_s": args.receive_delay_bound_ms / 1e3}
            mount = CameraMount.load(args.mount)
            if not mount.verified and camera is not None:
                print("warning: mount not verified; tracking will be refused", file=sys.stderr)
            envelope = FlightEnvelope(height_m=args.height_m, max_flight_s=args.max_flight_s,
                                      fence_m=args.fence_m, bench_props_off=args.bench_props_off,
                                      # dry run: no motor commands, so battery sag is irrelevant
                                      **({"min_vbat_arm_v": 3.4, "min_vbat_flight_v": 3.2} if args.dry_run else {}))
            summary = run_flight(uri=args.uri, output=args.output, limits=ControlLimits.load(args.limits),
                                 mount=mount, envelope=envelope, camera_args=camera, dry_run=args.dry_run,
                                 view_port=args.view_port if args.view else None)
            print(f"\nend: {summary['end_reason']}; log in {args.output}")
            return 0 if summary["end_reason"] in ("operator_quit", "not_confirmed") else 6
        if args.command == "aideck-record":
            from .acquisition.aideck import AIDeckStream, record_stream
            if args.frames is None and args.duration_s is None:
                args.frames = 100
            host = args.host or ("aideck.local" if args.protocol == "nanocockpit" else "192.168.4.1")
            if args.protocol == "nanocockpit":
                def client():
                    return AIDeckStream(host, args.port, timeout_s=args.timeout_s, send_replies=not args.no_replies)
            else:
                from .acquisition.wifistreamer import WifiImageStream

                def client():
                    return WifiImageStream(host, args.port, timeout_s=args.timeout_s)
            recover, max_recoveries = None, 0
            if args.recover_uri:
                from .hardware.aideck_recovery import PowerCycleRecovery
                recover = PowerCycleRecovery(args.recover_uri, host, wifi_connection=args.wifi_connection,
                                             boot_wait_s=args.boot_wait_s)
                max_recoveries = args.max_recoveries
                print(f"Recovery enabled: up to {max_recoveries} power cycles via {args.recover_uri} "
                      "(bench only; props off)")
            summary = record_stream(client, args.output, max_frames=args.frames, duration_s=args.duration_s,
                                    recover=recover, max_recoveries=max_recoveries)
            s = summary["stream"]
            print(f"{summary['frames_written']} frames to {args.output} ({summary['end_reason']}); "
                  f"recorder drops {summary['dropped_by_recorder']}")
            if len(summary["sessions"]) > 1:
                print(f"{len(summary['sessions'])} sessions, {summary['recoveries']} recoveries: "
                      + ", ".join(f"{s['frames']} frames ({s['end_reason'].split(':')[0]})"
                                  for s in summary["sessions"]))
            if args.protocol == "nanocockpit":
                print(f"camera drops {s['dropped_by_camera']}, checksum failures {s['checksum_failures']}, "
                      f"aborted buffers {s['aborted_buffers']}")
            else:
                print("camera drops not detectable (no frame counter); no checksums")
            for name in ("capture_interval_ms", "receive_interval_ms"):
                if summary[name]:
                    print(f"{name.split('_')[0]} interval mean {summary[name]['mean']:.1f} ms, "
                          f"max {summary[name]['max']:.1f} ms")
            print("clock mapping: " + ("none (age unknown; live results stale)" if summary["clock_mapping"]
                                       is None else f"±{summary['clock_mapping']['uncertainty_ns'] / 1e6:.1f} ms"))
            return 0 if summary["end_reason"] == "complete" else 4
        if args.command == "print-tag":
            from .target import write_tag_pdf
            path = write_tag_pdf(args.output, args.tag_id, args.size_mm, args.paper, args.compact)
            print(f"Wrote {path.resolve()}; print at 100% and measure the black square before setting tag_size_m.")
            return 0
        if args.command == "print-checkerboard":
            from .target import write_checkerboard_pdf
            path = write_checkerboard_pdf(args.output, args.columns, args.rows, args.square_mm, args.paper)
            print(f"Wrote {path.resolve()}; print at 100% and measure the squares before calibrating.")
            return 0
        if args.command == "hw-check":
            from .hardware.crazyflie_check import ConnectionStalled, run_bench_check
            expected = None
            if args.expect_decks is not None:
                expected = [] if args.expect_decks.strip().lower() == "none" else [
                    d.strip() for d in args.expect_decks.split(",") if d.strip()]
            try:
                summary = run_bench_check(args.uri, args.output, duration_s=args.duration_s,
                                          period_ms=args.period_ms, reconnects=args.reconnects,
                                          expected_decks=expected,
                                          power_cycle_first=args.power_cycle_first)
            except ConnectionStalled as exc:
                print(f"error: {exc}", file=sys.stderr)
                return 4
            acceptance = summary["acceptance"]
            print(dumps({"checks": acceptance["checks"], "decks": summary["decks_detected"],
                         "battery": summary["battery"]["vbat_v"]}))
            for line in summary["deck_console_lines"]:
                print(f"boot: {line}")
            for note in acceptance["notes"]:
                print(f"note: {note}")
            print("A04 " + ("PASS" if acceptance["pass"] else "NOT PASSED") + f"; evidence in {args.output}")
            return 0 if acceptance["pass"] else 5
        if args.command == "calibrate":
            ids = None
            if args.validation_ids:
                ids = [int(part) for part in args.validation_ids.split(",") if part.strip()]
            spec = CheckerboardSpec(args.columns, args.rows, args.square_m, args.square_uncertainty_m)
            result = calibrate(args.recording, spec, args.output,
                               validation_every=args.validation_every, validation_ids=ids,
                               min_training=args.min_training, min_validation=args.min_validation,
                               max_validation_rms_px=args.max_validation_rms_px)
            report = result.report
            print(f"Fitted {len(report['training_view_ids'])} training / "
                  f"{len(report['validation_view_ids'])} held-out views; "
                  f"held-out RMS {report['validation_rms_px']} px.")
            for warning in report["warnings"]:
                print(f"warning: {warning}")
            if not result.accepted:
                print("Calibration REJECTED; wrote calibration.rejected.json", file=sys.stderr)
                return 3
            print(f"Calibration: {(args.output / 'calibration.json').resolve()}")
            return 0
        if args.command == "simulate-live":
            delay = None if args.assumed_receive_delay_ms is None else args.assumed_receive_delay_ms / 1e3
            log = args.log.open("x") if args.log else None
            try:
                summary = simulate_live(args.recording, args.calibration, args.config, fps=args.fps,
                                        duration_s=args.duration_s,
                                        detector_delay_s=args.detector_delay_ms / 1e3,
                                        assumed_receive_delay_s=delay, out=sys.stdout, log=log)
            finally:
                if log:
                    log.close()
            print(dumps(summary))
            print("Simulation only: not latency evidence and not control eligible.")
            return 0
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
