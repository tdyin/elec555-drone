# ELEC555 drone: replayable AprilTag ranging

Monocular AprilTag ranging and closed-loop distance control for a Crazyflie 2.1 carrying an AI-deck camera and a Flow deck v2. The Python package records grayscale images with metadata, detects `tag36h11` using AprilTag 3, estimates calibrated depth and range, and saves overlays and placement-level error reports. It fits checkerboard camera calibrations with held-out validation, streams the AI-deck camera live, and runs a supervised flight loop that moves the drone to a set distance from the tag and holds it there. No drone is needed to run the demo or tests.

Progress and bench history: [development log](reports/development-log.md) and [per-job acceptance evidence](reports/job-log.md).

## Flight results

Closed-loop flights were flown on 2026-12-01 (gate G4: start about 0.9 m from a 160 mm tag, settle within 0.75 ± 0.10 m in 10 s, hold 20 s, land). One of six attempts passed: in g4-03 the first camera depth was 0.908 m, the hold began 2.1 s after tracking was enabled, and the 20 s hold had a mean deviation of +1.4 cm. Three more runs held the band but each missed one formal condition. Details, plots and limitations are in [reports/g4/RESULTS.md](reports/g4/RESULTS.md).

- Flown hardware: Crazyflie 2.1, AI-deck, Flow deck v2. No Multi-ranger deck was fitted.
- All distances are the camera's own estimates. There is no independent ground truth yet.
- The AI-deck stream can still freeze (upstream issue). None of the six logged flight sessions froze.

The flight logs are versioned in `data/flight/`. To reproduce the scores and the in-flight statistics:

```bash
.venv/bin/drone-ranging g4-score data/flight/g4-0{1..6}
.venv/bin/python scripts/flight_stats.py
```

`flight_stats.py` reports stream continuity, measurement availability and age, deadband use, and a check of camera depth against Flow-deck odometry.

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

The flights used the 160 mm tag in [docs/targets/tag36h11-id0-160mm-letter-compact.pdf](docs/targets/tag36h11-id0-160mm-letter-compact.pdf) with `configs/ranging.aideck.json`. A 96 mm tag was not detected reliably at 0.9 m.

## Calibrate the camera

Record checkerboard views at the actual stream resolution (for example with `record-images`), then:

```bash
.venv/bin/drone-ranging calibrate data/calibration/session-01 \
  --columns 7 --rows 5 --square-m 0.0251 --square-uncertainty-m 0.0002 \
  --output data/calibration/fit-01
```

A matching board is in [docs/targets/checkerboard-7x5-25mm-letter.pdf](docs/targets/checkerboard-7x5-25mm-letter.pdf) (landscape; `print-checkerboard` makes other sizes). Counts are inner corners; the square size must be measured. Every 5th detected view is held out (or pass `--validation-ids`). Only a fit meeting the held-out RMS target (default ≤1 px) is written as `calibration.json`; otherwise `calibration.rejected.json` is written and the command exits 3. See `calibration_report.json` for per-view errors, edge residuals, and coverage.

The calibration used in flight is `configs/calibration.aideck-jpeg-qvga.json`. It was fitted in the deployed 324×244 JPEG mode from 392 views and validated on 98 held-out views, with a held-out RMS of 0.416 px.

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

The AI-deck runs Bitcraze's WiFi image streamer, rebuilt to send 324×244 JPEG frames with a 50 ms frame delay (about 7 fps) and flashed over the Crazyflie radio (see [docs/setup.md](docs/setup.md)). Join the open `WiFi streaming example` network and run:

```bash
.venv/bin/drone-ranging aideck-record --output data/bench/a05-stream-01 --frames 100
```

This writes a normal recording that `replay` and `calibrate` accept, plus `stream_summary.json` with why the session ended, recorder drops, and receive intervals. Exit 0 means the requested frames arrived; 4 means the stream ended early (frames received so far are still finalized). This streamer has no frame counter, timestamp, or checksum, so camera-side drops are invisible and capture time is unknown. `aideck-latency` films a clock-driven tag on the laptop screen to bound the capture-to-receive delay. The measured bound is 310 ms (C02), and live processing and flight add it to the time since receipt to get a conservative measurement age.

The stream still freezes at random, after anywhere from under a second to about a minute ([upstream issue #150](https://github.com/bitcraze/aideck-gap8-examples/issues/150)); only a Crazyflie power cycle recovers it. For bench recording, `--recover-uri radio://0/80/2M/E7E7E7E7E7 --wifi-connection "Auto WiFi streaming example"` power-cycles the drone and continues the recording after each freeze. This is bench only and must never be used in flight; details are in [docs/setup.md](docs/setup.md).

`--protocol nanocockpit` selects the NanoCockpit client instead (camera counter, GAP8 timestamps, round-trip clock mapping). That firmware needs JTAG to flash and is not on the deck.

## Fly (operator only)

`fly` runs the supervised flight loop. The operator runs it in their own terminal, because the abort key needs a real TTY, and a spotter must be present. The G4 flights used:

```bash
.venv/bin/drone-ranging fly --output data/flight/<run> --mount configs/mount.json \
  --calibration configs/calibration.aideck-jpeg-qvga.json --config configs/ranging.aideck.json \
  --receive-delay-bound-ms 310
```

Limits come from `configs/control.json`: 0.10 m/s maximum speed, 0.20 m maximum displacement, a 0.6 s measurement age limit, and a 0.50–1.00 m, ±10° tracking envelope. The program will not start without a camera frame within 5 s. Tracking rides through measurement gaps of up to 0.4 s, then holds position and lands 1 s after the gap began unless the tag returns. A fence violation (default 0.30 m) or a low battery lands at once, and the abort key stops the motors. Run the props-off fault tests (tag loss, stale stream, abort key, radio loss) with `--bench-props-off` before any closed-loop flight.

## Project structure

```text
src/drone_ranging/
  acquisition/recording.py    recording writer, integrity checks, replay iterator
  acquisition/latest.py       latest-frame slot and drop-counting recorder queue
  acquisition/aideck.py       AI-deck NanoCockpit stream client, clock mapping, live recorder
  acquisition/wifistreamer.py  client for Bitcraze's AI-deck WiFi image streamer
  acquisition/preview.py      live camera view in a browser with checkerboard/tag overlay
  perception/detector.py     AprilTag 3 adapter and coded corner ordering
  perception/geometry.py     IPPE candidates, distortion handling, width baseline
  perception/pipeline.py     target selection, validity gates, results and overlays
  perception/live.py         measurement age policy, live worker, status display
  control/controller.py      bounded single-axis distance controller (pure)
  control/mounting.py        camera-to-body transform; refuses unverified mounts
  control/supervisor.py      flight state machine with fault/abort exits
  control/coordinator.py     supervisor + controller -> pluggable command sink
  control/flight.py          hardware-free flight loop and setpoint path (I/O injected)
  control/g4.py              G4 scorer for flight logs
  calibration.py             checkerboard detection, fit, held-out validation
  simulate.py                simulated live stream from a recording
  hardware/crazyflie_check.py  read-only Crazyflie bench check (cflib)
  hardware/analysis.py       pure analysis of bench-check logs
  hardware/flight_io.py      radio, camera, and keyboard adapters for the flight loop
  hardware/latency.py        capture-to-receive delay bound from a screen-clock tag
  hardware/aideck_recovery.py  bench-only power-cycle recovery for a frozen stream
  config.py                  validated calibration/target configuration and hashes
  reporting.py               pooled and placement-level metrics
  synthetic.py               deterministic tag and checkerboard renderer
  target.py                  printable tag36h11 and checkerboard PDFs at exact size
  cli.py                     demo, replay, record-images, calibrate, simulate-live, print-tag,
                             print-checkerboard, hw-check, aideck-record, aideck-preview,
                             aideck-latency, g4-score, fly
configs/                     flown calibration, ranging (ranging.aideck.json), control limits, and
                             verified mount; calibration.synthetic.json and mount.nominal.json are
                             placeholders, and ranging.json is for the 100 mm demo tag
scripts/                     G4 plots and the in-flight statistics behind the results
tests/                       geometry, detector, recording, calibration, live, control, CLI
data/flight/                 G4 flight logs (versioned)
data/{calibration,bench}/    local recordings, excluded from version control
docs/software.md             contracts, coordinate frames, limitations
reports/g4/                  G4 results summary and plots
reports/software-baseline.md     verification evidence and remaining work
```

Status (2026-12-03): the stream recorder, calibration, latency bound, props-off fault tests, and closed-loop flights have all been run on hardware; see [Flight results](#flight-results). Not yet done: radio loss or host-process loss during flight (unit and props-off tests only), an independent ground-truth check of the camera distances, and three consecutive G4 passes. The bench recordings behind the calibration, the 310 ms delay bound, and the 209/211 detection check are kept locally and are not in this repository; their summaries are in the [job log](reports/job-log.md). The [development plan](docs/DEVELOPMENT_PLAN.md) predates the flights and is partly out of date.
