# ELEC555 drone: replayable AprilTag ranging

An offline Python pipeline for the Crazyflie/AI-deck project. It records grayscale images with metadata, detects `tag36h11` using AprilTag 3, estimates calibrated depth and range, and saves overlays and placement-level error reports. It also fits checkerboard camera calibrations with held-out validation, simulates latest-frame live processing, and contains pure (I/O-free) flight supervision and distance-control logic. No drone is needed to run the demo or tests.

Progress and bench history: [development log](reports/development-log.md) and [per-job acceptance evidence](reports/job-log.md).

## Run it now

The project-local `.venv` is already installed in this workspace:

```bash
.venv/bin/python -m pytest -q
.venv/bin/drone-ranging demo --output reports/my-demo
```

The demo generates 300 frames, then runs the real AprilTag detector and pose solver. Output directories must be new; existing data is never overwritten. A completed example is already available under `reports/demo/`.

For a new environment, use Python 3.10 or newer (tested with Python 3.12.14 on macOS arm64 and Python 3.13.9 on Linux x86_64):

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

## Print the target

A ready-to-print target is in [docs/targets/tag36h11-id0-100mm-letter.pdf](docs/targets/tag36h11-id0-100mm-letter.pdf) (ID 0, 100 mm black square, matching `configs/ranging.json`). Print at 100% / actual size, check the rulers, then measure the black square with calipers and set `tag_size_m` to the measured value. Other IDs, sizes, or A4 paper:

```bash
.venv/bin/drone-ranging print-tag --output data/bench/tag.pdf --tag-id 0 --size-mm 100 --paper a4
```

## Calibrate the camera

Record checkerboard views at the actual stream resolution (for example with `record-images`), then:

```bash
.venv/bin/drone-ranging calibrate data/calibration/session-01 \
  --columns 7 --rows 5 --square-m 0.0251 --square-uncertainty-m 0.0002 \
  --output data/calibration/fit-01
```

A matching board is in [docs/targets/checkerboard-7x5-25mm-letter.pdf](docs/targets/checkerboard-7x5-25mm-letter.pdf) (landscape; `print-checkerboard` makes other sizes). Counts are inner corners; the square size must be measured. Every 5th detected view is held out (or pass `--validation-ids`). Only a fit meeting the held-out RMS target (default ≤1 px) is written as `calibration.json`; otherwise `calibration.rejected.json` is written and the command exits 3. See `calibration_report.json` for per-view errors, edge residuals, and coverage.

## Simulate live processing

```bash
.venv/bin/drone-ranging simulate-live reports/demo/recording \
  --calibration reports/demo/calibration.json --config reports/demo/ranging.json \
  --fps 30 --duration-s 30 --detector-delay-ms 80 --assumed-receive-delay-ms 30
```

Frames pass through a single-slot latest-frame mailbox; a slow detector skips frames rather than queueing them. Status lines show VALID/INVALID/STALE, age, and received/processed/skipped counts. Without a measured or assumed receive-delay bound, age is unknown and every result is STALE by design. This is a simulation, not latency evidence.

## Check the Crazyflie link (read-only)

With `pip install -e '.[hardware]'`, the radio plugged in, and **propellers removed**:

```bash
.venv/bin/drone-ranging hw-check --output data/bench/a04-new --expect-decks bcAI,bcFlow2
```

It logs battery, flags, attitude, RSSI, and link latency for 2 minutes, then reconnects 3 times. It never sends setpoints or writes parameters. Exit 0 means A04 passed, 5 means an acceptance check failed, and 4 means the connection stalled (try `--power-cycle-first`). Use `--power-cycle-first` to capture the boot log, which shows deck-detection errors. See [docs/setup.md](docs/setup.md).

## Record from the AI-deck camera

The AI-deck runs Bitcraze's original WiFi image streamer, flashed over the Crazyflie radio (A05; see [docs/setup.md](docs/setup.md)). Join the open `WiFi streaming example` network and run:

```bash
.venv/bin/drone-ranging aideck-record --output data/bench/a05-stream-01 --frames 100
```

This writes a normal recording that `replay` and `calibrate` accept, plus `stream_summary.json` with why the session ended, recorder drops, and receive intervals. Exit 0 means the requested frames arrived; 4 means the stream ended early (frames received so far are still finalized). This streamer has no frame counter, timestamp, or checksum, so camera-side drops are invisible and measurement age stays unknown (live results stale) until a receive-delay bound is measured or the streamer is rebuilt with timestamps (C02).

The stream freezes after a few seconds (upstream issue). For bench recording, `--recover-uri radio://0/80/2M/E7E7E7E7E7 --wifi-connection "Auto WiFi streaming example"` power-cycles the drone and continues the recording after each freeze. This is bench only and must never be used in flight; details are in [docs/setup.md](docs/setup.md).

`--protocol nanocockpit` selects the NanoCockpit client instead (camera counter, GAP8 timestamps, round-trip clock mapping). That firmware needs JTAG to flash and is not on the deck.

## Project structure

```text
src/drone_ranging/
  acquisition/recording.py    recording writer, integrity checks, replay iterator
  acquisition/latest.py       latest-frame slot and drop-counting recorder queue
  acquisition/aideck.py       AI-deck NanoCockpit stream client, clock mapping, live recorder
  acquisition/wifistreamer.py  client for Bitcraze's original AI-deck WiFi image streamer
  perception/detector.py     AprilTag 3 adapter and coded corner ordering
  perception/geometry.py     IPPE candidates, distortion handling, width baseline
  perception/pipeline.py     target selection, validity gates, results and overlays
  perception/live.py         measurement age policy, live worker, status display
  control/controller.py      bounded single-axis distance controller (pure)
  control/mounting.py        camera-to-body transform; refuses unverified mounts
  control/supervisor.py      flight state machine with fault/abort exits
  control/coordinator.py     supervisor + controller -> command sink (mock only)
  calibration.py             checkerboard detection, fit, held-out validation
  simulate.py                simulated live stream from a recording
  hardware/                  read-only Crazyflie bench check (cflib) and pure analysis
  config.py                  validated calibration/target configuration and hashes
  reporting.py               pooled and placement-level metrics
  synthetic.py               deterministic tag and checkerboard renderer
  target.py                  printable tag36h11 and checkerboard PDFs at exact size
  cli.py                     demo, record-images, replay, calibrate, simulate-live, print-tag, print-checkerboard
configs/                     examples; calibration is synthetic, mount is unverified
tests/                       geometry, detector, recording, calibration, live, control, CLI
data/{calibration,bench,flights}/  local data, excluded from version control
docs/software.md             contracts, coordinate frames, limitations
reports/software-baseline.md     verification evidence and remaining work
```

There is a read-only radio check and an AI-deck stream recorder (tested only against a simulated streamer so far), but no motor command path or flight telemetry ingestion; the flight supervisor and controller are exercised only against a mock command sink. Next work is the first real stream (A05) and real checkerboard captures, followed by bench validation. [Development plan](docs/DEVELOPMENT_PLAN.md) and [software baseline report](reports/software-baseline.md) track the distinction between implemented software and hardware acceptance.
