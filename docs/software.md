# Software contracts

## Recording API

```python
import time
import numpy as np
from drone_ranging.acquisition.recording import FrameMetadata, RecordingWriter

# Replace this placeholder with a decoded camera frame.
image = np.full((320, 320), 255, dtype=np.uint8)
with RecordingWriter("data/bench/example", {
    "kind": "bench",
    "camera": "fill in inspected model and stream version",
}) as writer:
    writer.append(image, FrameMetadata(
        frame_id=0,
        source_frame_id=0,                 # only when provided by acquisition
        receive_timestamp_ns=time.monotonic_ns(),
        capture_timestamp_ns=None,          # unknown is better than invented
        capture_clock="unknown",
        receive_clock="host_monotonic",
        clock_uncertainty_ns=None,
        source_encoding="gray8",
        camera_settings={"exposure": "record actual value"},
        dropped_since_previous=0,
        placement_id="bench-01",
        reference_depth_m=0.75,             # independent measurement, not vision
    ))
```

Only 2D `uint8` images are accepted. `frame_id` is a unique recording ID; `source_frame_id` can retain device counters for future continuity checks. Record the source encoding even though storage is lossless PNG. `dropped_since_previous` is an incremental count, not a cumulative counter. Camera settings and source clocks are preserved without inventing a clock mapping.

A recording directory is created exclusively. An initial manifest has `complete: false`; successful writer close atomically replaces it with the finalized frame count and SHA-256 of the frame index. Each indexed image has its own SHA-256, dimensions, and metadata. Replay checks the finalized manifest/index before yielding frames, then verifies each PNG before decoding it. Missing, changed, malformed, truncated, or escaping image paths fail explicitly. An exception inside the writer context leaves the recording incomplete. The format detects accidental corruption; it is not a signed authenticity mechanism.

Format version 1 uses:

- `manifest.json`: `schema_version`, `complete`, `storage_encoding`, `session`, `frame_count`, `frames_sha256`.
- `frames.jsonl`: one JSON object per image, with `path`, `width`, `height`, `sha256`, and a `metadata` object matching `FrameMetadata`.
- `frames/00000000.png`, etc.: grayscale pixels, indexed in append order. Filenames are independent of source/frame IDs.

Never manually edit a finalized index to add references: its checksum will no longer match. Re-record through the API with updated metadata, retaining the original dataset. Real reference measurements should be added when writing the dataset.

## Geometry and calibration

The camera frame is right-handed: +x image-right, +y image-down, +z forward. Output translation is the **tag center in camera coordinates**, in meters. `depth_m` is `translation_m[2]`; `range_m` is the Euclidean norm. Neither is a body-frame position or a flight command.

The public tag frame has +x to coded-tag right, +y up, and +z out of the printed face. Corners are tag-relative top-left, top-right, bottom-right, bottom-left; they rotate with the marker and must not be independently sorted by screen coordinates. Overlays number these corners 0-3. The adapter explicitly converts the AprilTag binding's corner sequence. An image rendered by OpenCV's tag generator is rotated 180° in the test renderer to match this coded frame.

The object corners are `(-s/2,+s/2,0)`, `(+s/2,+s/2,0)`, `(+s/2,-s/2,0)`, `(-s/2,-s/2,0)`. `s` is measured detection-corner spacing. The planar solver returns two possible poses, which are evaluated independently. Raw distorted image corners plus `K` and distortion coefficients enter the solver; distortion is not corrected twice.

An internal correspondence-preserving coordinate change avoids OpenCV 4.12's exact-half-turn rotation degeneracy: solve with a y-down/z-in frame and a cyclic corner offset, then restore the coded tag frame. Regression tests cover front-facing, tilted, off-center, and in-plane rotations every 15°. No pose is accepted merely because its depth looks reasonable; corner reprojection is recomputed in the original frame.

`Calibration` supports standard OpenCV distortion coefficient vectors of length 4, 5, 8, 12, or 14. `Calibration.scaled(width, height)` supports a pure resize with pixel-center mapping: `u' = (u + 0.5) * sx - 0.5`. It scales focal lengths and principal point accordingly. It does not model a crop, mirror, lens change, rotation, or camera readout-mode change. The replay pipeline requires exact image dimensions; scaling must be explicit.

`width_depth_m` is a diagnostic front-facing estimate based on horizontal pixel spans after distortion correction. It is unreliable under yaw or in-plane rotation and is never a fallback for a rejected pose. It can be null even on a valid pose when the tag's horizontal span vanishes.

## Validity and evidence

Default gates are proposed settings in `configs/ranging.json`, not validated operating limits. The pipeline rejects:

| Reason | Meaning |
| --- | --- |
| `calibration_size_mismatch` | Input dimensions differ from calibration |
| `no_tag` / `wrong_id` | Desired marker absent |
| `duplicate_target` | Multiple detections of the requested ID; no arbitrary selection |
| `invalid_corners` | Nonfinite, malformed, or nonconvex corners |
| `corrected_bits` | More decoded bit corrections than permitted |
| `clipped_target` | Corners touch the configured image border margin |
| `small_footprint` | At least one visible edge is shorter than the minimum |
| `pose_solver_failed` | OpenCV could not compute pose candidates |
| `no_positive_finite_pose` | No finite candidate with all corners in front of camera |
| `poor_reprojection` | Best candidate exceeds RMS pixel error threshold |
| `ambiguous_pose` | Two acceptable poses have similar error but distinct normals |
| `outside_depth_limits` | Candidate depth falls outside configured numeric bounds |

Rejected estimates expose null depth/range/translation/rotation values. Corner geometry, candidate count, bit corrections, decision margin, and reprojection RMS remain available when meaningful. RMS uses the Euclidean pixel error per corner, averaged across four corners; it is not the per-coordinate error convention some APIs return.

Ambiguity currently means both candidates have RMS ≤2 px, error difference <0.25 px, and normal separation >5°. Identical/nearly identical candidates are not falsely flagged as distinct. These thresholds require real-data evaluation. No temporal smoothing hides rejected measurements.

## Replay and reports

`RangingPipeline.process(Frame)` produces one JSON-ready record with source metadata, calibration/config hashes, dimensions, and an estimate. All records are explicitly offline and ineligible for control. The library does not connect to a camera or aircraft on import or when replaying.

The CLI saves complete calibration/configuration, recording manifest, and package versions with the summary. Numeric JSON is strict: NaN/Infinity are rejected and unavailable values are null. Runtime is separate so numerical outputs can be compared directly across repeated runs.

Availability rates use all recorded frames as denominator. Frames dropped before recording are counted separately, because their images are unavailable. Accuracy metrics use only valid estimates with independently supplied reference depth. They include MAE, RMSE, bias, p95 absolute error, and mean absolute relative error. Reports show per-placement results and equal-weight placement means/sample standard deviations; pooled frame metrics are explicitly labeled. No-reference and zero-valid groups retain counts and have null error metrics. Sample standard deviation needs at least two contributing placements.

The summary does not automatically claim G1 passes. Independent placements, reference uncertainty, lighting, target dimensions, and correct camera settings must first be verified. A synthetic scene repeated 50 times is one rendered case, not 50 experimental replicates.

## Checkerboard calibration (B04 software)

```bash
.venv/bin/drone-ranging calibrate data/calibration/session-01 \
  --columns 7 --rows 5 --square-m 0.0251 --square-uncertainty-m 0.0002 \
  --output data/calibration/fit-01
```

`--columns`/`--rows` count **inner** corners; `--square-m` is the measured spacing. Every frame of the recording is searched with OpenCV's sector-based detector; frames without a full board are listed in `undetected_frame_ids`. Every 5th detected view (sorted by frame ID) is held out unless `--validation-ids` names them explicitly. The fit (`k1 k2 p1 p2 k3` model) uses training views only; each held-out board pose is then re-estimated with the fitted intrinsics and its Euclidean per-corner RMS reported. Held-out RMS checks model consistency; it is not an independent ranging accuracy measurement.

Defaults require ≥20 training and ≥5 held-out views and held-out RMS ≤1 px. The report contains per-view errors and sharpness, center/edge residual RMS (edge = radius ≥0.6 of half-diagonal), 3×3 training coverage counts, warnings, the recording manifest, and package versions. A fit that misses the target is written only as `calibration.rejected.json` and the command exits 3. Insufficient views or malformed data fail without a calibration file.

## Live latest-frame processing (C01 software)

`acquisition/latest.py` provides `LatestFrameSlot`, a single-slot mailbox: a new frame replaces any unprocessed one and increments `overwritten`. Live processing therefore never builds a queue. `DropCountingQueue` is a separate bounded, non-blocking FIFO for recording that counts drops.

`perception/live.py` defines measurement age as an upper bound on time since capture:

| Basis | Requires | Age |
| --- | --- | --- |
| `mapped_capture_clock` | `ClockMapping` for the frame's named capture clock | `now − (capture + offset) + uncertainty` |
| `receive_plus_bound` | host-monotonic receive time and a **measured** `receive_delay_bound_ns` (C02) | `now − receive + bound` |
| `unknown` / `clock_error` | neither, or a timestamp in the future | none; classified stale |

`classify` returns `stale` whenever age is unknown or exceeds `max_age_ns` (250 ms default), even for a valid estimate; otherwise `valid` or `invalid`. `LiveRangingWorker` processes only the newest frame, converts detector exceptions into `processing_exception` invalid results, and never lets an older or repeated frame ID replace a newer result. `LiveStatus` hides depth/range unless the state is `valid`; `format_status` renders a one-line display.

`drone-ranging simulate-live` streams a finalized recording through the slot and worker at `--fps`, optionally slowing detection with `--detector-delay-ms`. Frames are re-stamped at injection with unknown capture time; without `--assumed-receive-delay-ms` everything is stale by design. Its output is labeled `simulated_live`, `control_eligible: false`, and is not latency evidence.

## AI-deck stream client (A05/C02 software)

`acquisition/aideck.py` implements the NanoCockpit streamer protocol from aideck-gap8-examples 2026.10.2 without the vendor package:

- `TCPFramer` splits `[u16 length][CPX header][payload]` frames and rejects oversize lengths or unknown CPX versions. `BufferReassembler` rebuilds BUFFER_BEGIN/DATA sequences. It ignores the sender's 4-byte padding, verifies CRC32 when the sender provides one, and counts aborted buffers, stray packets, and checksum failures. It never guesses missing data.
- `decode_image` accepts only metadata v10, gray8, and an exact `width × height` payload.
- `FrameSequencer` unwraps the 32-bit GAP8 µs clock and the 8-bit camera counter into `capture_timestamp_ns` (clock `aideck_gap8_frame_end_us`) and `dropped_since_previous`. Gaps of 255 frame periods or more are flagged as ambiguous. A clock that does not advance ends the session.
- `ClockOffsetEstimator` bounds the GAP8-to-host offset from below and above. The upper bound holds because a frame cannot arrive before capture. The lower bound holds because the GAP8 cannot receive a reply before the host sends it. It uses a 5 s window plus 100 ppm drift and returns a `ClockMapping` that `AgePolicy` can consume. Without reply stats (the stock streamer) it returns nothing.
- `AIDeckStream` is one TCP session. Frame IDs are a per-session host sequence, and capture timestamps are only comparable within a session. Timeouts, remote close, and protocol errors raise; reconnecting is left to the caller and never re-enables anything.
- `record_stream` writes through a bounded drop-counting queue on a separate thread and finalizes whatever arrived. Recorder drops appear as `frame_id` gaps and in `stream_summary.json`.

The capture timestamp marks the end of readout, so exposure started earlier by the exposure plus readout time. That interval is not included in the age bound and must be accounted for in C02. Testing so far uses a simulated streamer built from the vendor C sources' packet layout, not a real device.

### Original WiFi image streamer

`acquisition/wifistreamer.py` (`WifiImageStream`) reads Bitcraze's original streamer (`examples/other/wifi-img-streamer`), which is what the deck runs. Its TCP length field includes the 2 CPX bytes. `WifiImageAssembler` accepts only GAP8→host APP packets, and only an 11-byte `0xBC` header with depth 1, raw or JPEG, and a raw size equal to `width × height`. Data must add up exactly to the declared size; an overrun ends the session. Other CPX packets are counted and skipped. Frames carry no capture time (`capture_clock = "unknown"`), no source counter, and no checksum, so `dropped_since_previous` is always 0 and does not mean "no drops". `record_stream` takes either client.

## Flight control logic (F02-F04 software, no I/O)

The `control` package contains pure logic only. There is no radio adapter or motor command path.

- `controller.ControlLimits` loads `configs/control.json`. Validation enforces the plan's initial caps (≤0.10 m/s, ≤0.20 m commanded displacement, ≤250 ms age) and a setpoint inside the depth envelope. Gain, acceleration, envelope, and bearing values are untuned placeholders.
- `controller.step` is a proportional, deadbanded, no-integral controller. `velocity_mps` is along the optical axis, positive toward the target. It applies speed, acceleration, and commanded-displacement-budget limits in that order and reports which limits acted. Invalid, unknown-age, stale, out-of-envelope, or off-axis (bearing) measurements, and bad periods, zero translation immediately without a ramp.
- `mounting.CameraMount` holds the `body_from_camera` rotation (body: +x forward, +y left, +z up). It rejects non-rotations, requires the optical axis within 5° of one horizontal body axis, and refuses to produce velocity unless `verified` is true. `configs/mount.nominal.json` is a nominal, **unverified** forward mount; F01 must measure it.
- `supervisor.Supervisor` implements DISARMED → READY → TAKEOFF → HOLD → TRACK → LAND → DISARMED plus ABORT. Abort overrides everything and needs landed status plus explicit disarm to clear. Link, positioning, battery, or boundary faults while airborne request LAND. TRACK requires a one-shot operator enable after ≥`reacquire_s` of continuously acceptable measurements. Losing the measurement in TRACK switches to HOLD immediately. From then on HOLD stays vision-supervised for the flight: any unacceptable tick starts the `vision_loss_land_s` timer, only `reacquire_s` of continuously acceptable measurements cancels it (no auto-resume), and expiry requests LAND. The operator can disengage vision supervision only while the measurement is acceptable. Observation-only hovers that never entered TRACK do not land on target loss.
- `coordinator.FlightCoordinator` combines both at its own command cadence and sends `FlightCommand`s to a sink (`MockCommandSink` for tests). It returns a control record with frame ID, measurement age, state transition, health, operator input, requested and bounded velocity, limits, and commanded displacement. An unverified mount keeps it out of TRACK.

A host-side LAND after `link_lost` cannot reach the vehicle; installed firmware timeout behavior must be measured separately (F06).

## Deliberately unfinished integration

- The AI-deck client is untested on hardware; live ranging from the stream (stream → `LatestFrameSlot` → `LiveRangingWorker`) is not wired into a CLI command yet.
- Real checkerboard captures and their held-out validation (B03/B04 acceptance) need the actual camera.
- Capture-to-host clock mapping and receive-delay bounds must be measured (C02); the age policy only consumes them. Frozen-frame detection is not implemented. A repeated image may be a stationary scene; pixel equality alone is not proof of a frozen camera.
- There is no radio adapter, firmware command path, or telemetry ingestion. Controller gains and acceleration limits are untuned; the camera mount is unmeasured.
- The renderer uses a pinhole camera, a perfect planar print, supersampling, and no sensor noise/motion blur. Distortion is exercised separately with exact projected-corner tests, not the raster renderer.
- Reports currently retain per-frame results in memory, and the reader loads the JSONL index. This is suitable for short bench recordings, not unbounded live operation.

## References for implementation choices

- [AprilTag 3 Python binding](https://github.com/pupil-labs/apriltags): detector options and detection metadata.
- [AprilTag source](https://github.com/AprilRobotics/apriltag/blob/master/apriltag.c): homography/corner conventions.
- [OpenCV pose solver documentation](https://docs.opencv.org/4.1.2/d9/d0c/group__calib3d.html): IPPE square object-point ordering and distortion inputs; the implementation is tested with pinned OpenCV 4.12.0.
