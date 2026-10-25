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

## Deliberately unfinished integration

- Real AI-deck framing/transport, reconnect, and live timestamps need a captured stream and verified firmware choice.
- Checkerboard acquisition, calibration fitting, and held-out real-image validation are still pending; configuration loading/scaling is implemented.
- Capture-to-host clock mapping, age bounds, stale/frozen-frame detection, pacing, and latest-frame scheduling are not implemented. Historical replay timestamps are preserved as data only. A repeated image may be a stationary scene; pixel equality alone is not proof of a frozen camera.
- There is no flight state machine, controller, radio adapter, or motor command path.
- The renderer uses a pinhole camera, a perfect planar print, supersampling, and no sensor noise/motion blur. Distortion is exercised separately with exact projected-corner tests, not the raster renderer.
- Reports currently retain per-frame results in memory, and the reader loads the JSONL index. This is suitable for short bench recordings, not unbounded live operation.

## References for implementation choices

- [AprilTag 3 Python binding](https://github.com/pupil-labs/apriltags): detector options and detection metadata.
- [AprilTag source](https://github.com/AprilRobotics/apriltag/blob/master/apriltag.c): homography/corner conventions.
- [OpenCV pose solver documentation](https://docs.opencv.org/4.1.2/d9/d0c/group__calib3d.html): IPPE square object-point ordering and distortion inputs; the implementation is tested with pinned OpenCV 4.12.0.
