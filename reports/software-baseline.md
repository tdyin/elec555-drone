# Offline software baseline — 2026-10-25

Implemented package version: **0.1.0**. Tested on macOS arm64 with Python 3.12.14, OpenCV 4.12.0.88, NumPy 2.2.6, pupil-apriltags 1.0.4.post11, and pytest 8.4.2. Exact environment versions are in `requirements-lock.txt`.

## Verification

| Check | Result |
| --- | --- |
| `.venv/bin/python -m pytest -q` | **95 passed** |
| `.venv/bin/python -m pip check` | No broken requirements |
| Build wheel with `pip wheel --no-deps --no-build-isolation` | Successful |
| 300-frame recording round-trip | Pixel values, dimensions, timestamps, source encoding, settings, drop counts, and references preserved |
| 300-frame real-detector demo and replay | 150 valid; 50 ambiguous poses; 50 no-tag; 50 wrong-ID |
| Repeated replay | Byte-identical estimates and identical summary; runtime kept separate |
| Integrity failures | Truncated index/PNG, incomplete writer, bad dimensions/counts, malformed manifest, and escaping paths rejected |
| Geometry | Known translations/rotations, distortion, resized intrinsics, yaw bias, and exact-half-turn regression cases pass |
| Invalid input | No stale pose reuse; unavailable measurements and empty-group errors are null |
| CLI | Image import, module entrypoint, no-overwrite behavior, and partial-output marker tested |
| Overlay inspection | Front-facing, tilted, and blank-frame outputs inspected |

The demo and its generated evidence are under `reports/demo/` (ignored generated data). Reproduce with a new directory:

```bash
.venv/bin/drone-ranging demo --output reports/new-demo
```

## Synthetic demo results

| Rendered case | Frames | Result | MAE on accepted frames |
| --- | --- | --- | --- |
| Front-facing, 0.5 m | 50 | Valid | 0.315 mm |
| Front-facing, 0.75 m | 50 | Valid | 6.947 mm |
| Off-center, 1.0 m | 50 | Ambiguous pose rejected | Unavailable |
| Yaw 30°, 0.6 m | 50 | Valid | 0.283 mm |
| Blank image | 50 | No tag | Unavailable |
| Different tag ID | 50 | Wrong ID | Unavailable |

These are ideal rendered scenes repeated for pipeline testing, not measured drone performance. The conservative ambiguity rejection is expected; no threshold was relaxed to make the demo fully valid. Actual printed-marker and camera errors may be larger.

## Progress against the development plan

| Plan job | Software status | Remaining acceptance work |
| --- | --- | --- |
| B02 | Writer/replay and 300-frame round-trip implemented and tested | Real acquisition integration and G0/A06 prerequisites |
| B04 | Validated calibration schema, hashes, and explicit resizing implemented | Calibration fitting, checkerboard captures, held-out real-image validation |
| B05 | AprilTag 3 detection and numbered overlays implemented and tested | Real target/images and print/camera verification |
| B06 | Width baseline, pose candidates, depth/range distinction, and exact geometry tests implemented | Verification with measured calibration and real geometry |
| B07 | Rejection gates and null invalid outputs implemented and tested | Threshold sensitivity and operating-envelope validation |
| B10 | Placement metrics and availability summaries implemented and tested | Independently surveyed G1 dataset and actual gate decision |
| C03 | Replayable estimate logs implemented | Live timing/failure injection, stale/frozen frames, and reconnect behavior |

No hardware or flight gate has passed. Next software work should implement checkerboard calibration fitting and a tested decoder for the actual AI-deck stream once its firmware/format is known. Physical acquisition and real-camera calibration remain the next integration prerequisites.
