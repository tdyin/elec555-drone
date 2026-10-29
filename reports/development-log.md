# Development log

Coverage: initial software baseline through 2026-10-26, 16:03 (UTC-05:00).
This is a retrospective engineering log, not a flight log. Dates group recorded
work; only commit times below are exact Git timestamps.

This log records context, decisions, and open problems. It deliberately does not
repeat measurements: results and acceptance status are in
[job-log.md](job-log.md), synthetic demo and test figures in
[software-baseline.md](software-baseline.md), and versions, hashes, and recovery
procedures in [setup.md](../docs/setup.md) and [hardware.md](../docs/hardware.md).

## 2026-10-25: Offline baseline

Established a replayable AprilTag ranging pipeline that does not need a drone:
lossless recording with integrity checks, AprilTag 3 detection, calibrated pose
with separate depth and range, measurement rejection, overlays, synthetic
scenes, deterministic replay, placement-level reporting, and the CLI.

These are software checks, not measurements of camera accuracy or drone
performance. Results: [software-baseline.md](software-baseline.md).
Commit: `0ea07b2` (`init`, 2026-10-25 18:12:52 UTC-05:00).

## 2026-10-25 to 2026-10-26: Calibration, scheduling, and mock control

Added checkerboard calibration with held-out validation, the newest-only frame
mailbox and live status, the bounded distance controller, mount validation, the
flight supervisor, and a coordinator against a mock command sink. Design choices:

- A failed calibration is written as `calibration.rejected.json`, never silently
  accepted.
- Unknown measurement age counts as stale; simulated delays are not timing
  evidence.
- An unverified camera mount cannot enable visual tracking.

Bug fixed: a single good frame used to cancel the vision-loss landing timer.
Recovery now requires sustained good measurements, and tracking never resumes
automatically.

Jobs B02, B06, B07, C01, F02, and F03 were checked off on software evidence only
([job log](job-log.md)). Commit: `4c7364c` (2026-10-26 10:01:29 UTC-05:00).

## 2026-10-26: Radio and hardware diagnostics

Added the optional `cflib` dependency and the read-only `hw-check` command. It
sends no setpoints, arms nothing, and writes no parameters;
`--power-cycle-first` requests an STM32 reset.

The first connection stalled on the memory-subsystem query; a remote STM32 power
cycle fixed it and the root cause is unknown (see the Incident note in the
[job log](job-log.md#hardware-session-2026-10-26-props-off-read-only) and
[setup.md](../docs/setup.md)). The first A04 run then failed only because no
decks were detected.

### Deck detection

The installed firmware stops enumerating at the first unreadable deck ID, so one
bad contact can hide every deck. Intermittent 1-wire contact was suspected, not
proven; reseating the stack fixed it. Boot outcomes and the full-stack A04 pass
are in the [job log](job-log.md#hardware-session-2026-10-26-props-off-read-only);
the isolation procedure is in
[hardware.md](../docs/hardware.md#deck-detection-fault-2026-10-26).

Note when reading deck parameters: the Flow deck v2 sets both `bcFlow2` and
`bcZRanger2`, so four true parameters mean three physical decks. With the Flow
deck present the firmware selects the Kalman estimator.

Desk range and flow readings were observed but do not establish positioning
accuracy, floor suitability, or flight readiness.

### Host tools and inventory

cfclient runs from a separate environment for console inspection; only one
process should own the radio at a time. The Olimex programmer is present but its
USB-B cable is missing. Photos and the positioning test were deferred by the
owner. The 42 g nominal total from Bitcraze's base mass and recommended payload
is not a certified margin or a flight approval.

## 2026-10-26: Firmware update and camera preparation

With owner approval, installed Crazyflie release 2026.10 (versions and hashes in
[setup.md](../docs/setup.md); result in the job log's A03 firmware and A04 rerun
rows). One boot after flashing again showed no decks and a normal reboot fixed
it, so deck detection should still be monitored.

The AI-deck WiFi and CPX router confirm ESP32 networking only, not GAP8 image
streaming. The GAP8 streamer release and viewer are prepared outside the
repository (see [setup.md](../docs/setup.md)). The streamer's default mode is
160x160 grayscale at 60 fps; calibration must match whatever mode is finally
deployed.

Remaining setup blockers:

- Obtain the Olimex USB-B cable and confirm the ARM-JTAG-20-10 adapter.
- Get owner-approved Docker access; the current user cannot use its socket and
  the SDK image is not pulled.
- Flash GAP8 over JTAG. This overwrites its bootloader; OTA recovery needs the
  vendor procedure.

No GAP8 flash or privilege/group change has been made.

## 2026-10-26: Repository checkpoint

Added pure hardware-analysis tests and reran the full suite and `pip check`
before committing (counts in the [job log](job-log.md) header). Commit:
`711ba23` (2026-10-26 16:00:22 UTC-05:00).

Pushed `4c7364c` and `711ba23` to `origin/main` over SSH because HTTPS
authentication was unavailable; the saved remote URL was not changed. This log
was written after that push.

## 2026-10-26 (evening): Photos, print targets, and stream client

The owner added photos of the drone and scale (`photo/`). Reviewing them established the camera direction and deck order; results are in [hardware.md](../docs/hardware.md) and the A01/A02 photo rows of the [job log](job-log.md). Two items keep both jobs open: the AI-deck revision is not legible, and the battery lead loops under the back-left propeller arc. The photos show propellers fitted, which is a reminder to remove them before powered bench work.

Added vector PDF generators for the tag and the calibration checkerboard (`print-tag`, `print-checkerboard`) and committed ready-to-print copies under `docs/targets/`. They were checked by rendering the PDFs and detecting them with the project's own detectors.

Added the AI-deck stream client (`aideck-record`), written from the vendor client and GAP8 sources rather than depending on them. Its tests found a field-offset bug before any hardware was involved. Reading the vendor sources showed that the prebuilt streamer sends replies one way only and adds no checksums. Measured image age (C02) therefore needs a rebuilt streamer; until then, live results stay stale by design.

## 2026-10-27/28: JTAG blocked, camera reached over the air

The USB-B cable arrived and Docker access was set up, but the Olimex never saw a chip on either AI-deck JTAG header, in either plug orientation, while the deck was demonstrably powered. Nothing was written. The fault is most likely in the programmer chain and is still open.

Rather than wait, the AI-deck was switched to Bitcraze's original firmware pair, which flashes over the Crazyflie radio. This worked first time and proved the factory GAP8 bootloader was intact. It gave the project's first real camera frames. They confirmed the camera direction, upright orientation, a monochrome sensor, and that a front propeller intrudes at the image edge. The cost is a protocol with no frame counter or timestamps, so C02 now depends on a measured receive-delay bound or a rebuilt streamer. The stream also stops after a few seconds; that is the next problem. Numbers are in the [job log](job-log.md).

## 2026-10-28: Recorder for the original streamer, freeze, recovery

`aideck-record` gained a client for the original WiFi streamer, now the default, and recorded 100 real frames that replay. Writing it surfaced a flaky test in the NanoCockpit client. The cause was a real bug: replies were timestamped after sending, which could make the clock bound unsafe. They are now stamped before sending.

The freeze turned out to be upstream issue #150. Bitcraze never fixed it in this streamer and recommends NanoCockpit, which needs JTAG. The owner had decided to drop JTAG once over-the-air flashing worked. After learning this, the owner asked for one more JTAG attempt, which again found no chip on the cable. JTAG remains blocked on a physical check of the cable path.

To keep calibration and bench ranging moving, the recorder can now recover from a freeze. One recording spans several stream sessions, and between sessions a bench-only hook power-cycles the Crazyflie over the radio, rejoins the deck's WiFi, and waits for ping. Each session and recovery is logged, and frame IDs stay unique across sessions. This is for bench data only: each freeze costs about 30 s, and cutting power in flight would drop the vehicle. A stable stream is still required before any flight gate.

The first hardware run of recovery failed. After the power cycle the deck's WiFi never came up, and radio connections hung. The JTAG programmer was plugged into the AI-deck at the time. The working hypothesis, not yet tested, is that it holds the GAP8 in reset. With the ribbon unplugged and a battery power cycle, the access point came back. A 3-minute run then recovered from all five freezes automatically. Frames still arrived only about 11% of the time, because each recovery costs about 25 s, so this unblocks bench data collection but not live use.

## Status and next work

Checked-off jobs and their evidence are listed in the [job log](job-log.md).
**No flight has been performed or approved, and no arming or motion commands
were sent.**

Next work, in gated order:

1. Close A01-A02: secure the battery lead and photograph the AI-deck revision.
2. A05: get a stable stream (test recovery with the JTAG cable unplugged; try a slower rebuilt
   streamer with a frame counter and timestamp, flashed over the air), then save 100 frames
   with the printed-arrow orientation check. JTAG/NanoCockpit stays open pending a cable check.
3. Verify simultaneous camera/radio operation and the combined bench gate (A06/G0).
4. Collect real checkerboard/target data, fit and validate calibration, and pass
   stationary ranging acceptance (B-series).
5. Measure freshness (C02; the current streamer has no timestamps) and inject stream faults (C03).
6. Perform the positioning test (D01), implement the single flight command path and
   abort/watchdog handling, and pass props-off fault checks before considering separately
   supervised flight gates.
