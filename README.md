# ELEC555 drone: replayable AprilTag ranging

An offline Python pipeline for the Crazyflie/AI-deck project. It records grayscale images with metadata, detects `tag36h11` using AprilTag 3, estimates calibrated depth and range, and saves overlays and placement-level error reports. No drone is needed to run the demo or tests.

## Run it now

The project-local `.venv` is already installed in this workspace:

```bash
.venv/bin/python -m pytest -q
.venv/bin/drone-ranging demo --output reports/my-demo
```

The demo generates 300 frames, then runs the real AprilTag detector and pose solver. Output directories must be new; existing data is never overwritten. A completed example is already available under `reports/demo/`.

For a new environment, use Python 3.10 or newer (tested with Python 3.12.14 on macOS arm64):

```bash
python3.12 -m venv .venv
.venv/bin/python -m pip install -r requirements-lock.txt
.venv/bin/python -m pip install --no-build-isolation --no-deps -e .
```

`requirements-lock.txt` pins the tested runtime and development packages. It is a version snapshot, not a cross-platform wheel/hash lock. Normal package installation is also supported with `pip install -e '.[dev]'`.

## Outputs

A demo contains:

```text
calibration.json              explicitly synthetic intrinsics
ranging.json                  target size, ID, and rejection thresholds
recording/manifest.json       format version, session provenance, integrity hashes
recording/frames.jsonl        per-frame metadata and image index
recording/frames/*.png        lossless grayscale images
results/estimates.jsonl       one valid or rejected result per recorded frame
results/summary.json          availability, errors, placement statistics, versions
results/overlays/*.png        numbered corners and depth/range or rejection reason
results/runtime.json         offline wall-clock runtime, separate from stable outputs
```

The six demo scenarios are front-facing at 0.5 and 0.75 m, off-center at 1.0 m, 30° yaw at 0.6 m, no tag, and wrong ID. The current conservative ambiguity gate rejects the off-center example. Each scene is repeated 50 times to exercise recording/replay; these are **not independent experimental placements**.

Synthetic images check software integration. They do not validate a real camera, flight readiness, operating range, or latency. The sample calibration must be replaced with measured AI-deck intrinsics before real ranging.

## Replay a recording

```bash
.venv/bin/drone-ranging replay reports/demo/recording \
  --calibration reports/demo/calibration.json \
  --config reports/demo/ranging.json \
  --output reports/replay-example \
  --overlays
```

Replay preserves original timestamps and runs as fast as processing allows. It does not pretend old frames are live, measure camera latency, or infer freshness from host receipt time. All output records identify `mode: offline_replay` and `control_eligible: false`. Repeated replay with the same dependencies and configuration produces identical `estimates.jsonl` and `summary.json`; runtime is saved separately.

Invalid results have null distance/pose values and an explicit reason. They never reuse the preceding frame's estimate. Reports retain failure counts; placements without valid reference pairs have null error metrics rather than zero error.

A failed replay exits nonzero and leaves an `INCOMPLETE` marker if it already created output. Do not use a partial run as completed evidence. A damaged or unfinished recording is rejected; the reader never silently skips corrupt frames.

## Use your own saved images

```bash
.venv/bin/drone-ranging record-images /absolute/path/to/images \
  --output data/bench/imported --fps 20

.venv/bin/drone-ranging replay data/bench/imported \
  --calibration /absolute/path/to/measured-calibration.json \
  --config configs/ranging.json \
  --output reports/imported-results --overlays
```

Images are imported in lexicographic filename order; zero-pad sequence numbers. PNG, JPEG, and BMP are supported. Color images are converted to grayscale and stored losslessly; this does not undo original JPEG loss. `--fps` creates an explicitly synthetic receive timeline, not capture timestamps. Optional `--settings camera-settings.json` stores a JSON object of known camera settings.

For real timestamps, dropped-frame counts, placement IDs, or surveyed reference depth, use the recording API in [docs/software.md](docs/software.md). The CLI importer cannot infer these from filenames. Frame dimensions must exactly match calibration; resizing/cropping is never performed silently. Set `tag_size_m` to the measured distance between detection corners, excluding the surrounding white paper.

## Project structure

```text
src/drone_ranging/
  acquisition/recording.py    recording writer, integrity checks, replay iterator
  perception/detector.py     AprilTag 3 adapter and coded corner ordering
  perception/geometry.py     IPPE candidates, distortion handling, width baseline
  perception/pipeline.py     target selection, validity gates, results and overlays
  config.py                  validated calibration/target configuration and hashes
  reporting.py               pooled and placement-level metrics
  synthetic.py               deterministic image generator
  cli.py                     demo, record-images, replay
configs/                     example configurations; calibration is synthetic
tests/                       geometry, detector, recording, CLI, metrics regressions
data/{calibration,bench,flights}/  local data, excluded from version control
docs/software.md             contracts, coordinate frames, limitations
reports/software-baseline.md     verification evidence and remaining work
```

There is no radio client, motor control, live camera adapter, or flight supervisor in this version. Next work is a real stream adapter and checkerboard calibration workflow, followed by bench validation. [Development plan](DEVELOPMENT_PLAN.md) and [software baseline report](reports/software-baseline.md) track the distinction between implemented software and hardware acceptance.
