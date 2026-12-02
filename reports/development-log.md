# Development log

Coverage: initial software baseline through 2026-12-01 (frozen for the presentation).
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

## 2026-10-29 to 2026-11-30: Streamer, calibration, and the flight command path (summary)

This period was not logged as it happened. Git history and `data/bench/` hold the details. The
GAP8 now runs a rebuilt wifi-img-streamer (JPEG, QVGA, 50 ms frame delay, about 7 fps), flashed
over the air. It still freezes (upstream issue #150). On 2026-11-30 the owner decided to fly on it
as it is. The supervisor stops motion and lands when the data goes stale, and failed attempts are
retried. The LARICS UDP firmware route was rejected as too risky this close to the deadline.

Camera calibration was redone in the deployed JPEG QVGA mode (B04: 490 views, held-out RMS
0.42 px). The real flight command path and the `fly` CLI were added (F04/F05), with typed
confirmation, an abort key, and battery and fence checks. A Claude Code harness was also added,
with rules that keep motor-spinning commands with the owner.

## 2026-12-01: Latency bound, fault tests, and first closed-loop flights

On the bench:

- **Latency.** A screen-clock tag test (`aideck-latency`) measured a 310 ms capture-to-receive
  delay bound (C02). The owner raised the measurement age limit to 0.6 s to match.
- **Tag.** A 160 mm compact tag replaced the 96 mm one so that it is detected reliably at 0.9 m
  (209/211 frames).
- **Mount.** The camera mount was verified as forward-facing (F01).
- **Operator view.** `fly --view` gives the operator a browser view of the camera, the tag overlay
  and the flight state. Keys, including abort, work in that window too.
- **Fault tests.** Props-off tests (f06-vis-06/07) showed the expected stop-and-land for tag loss,
  a stale stream, leaving the range envelope, and the direction sign.
- **Camera check.** One test, vis-05, got no frames at all because the GAP8 was frozen before the
  start. `fly` now refuses to start unless a frame arrives within 5 s. Later failures of this check
  had a different cause: the laptop was on the wrong WiFi network.

In flight:

1. **Battery threshold.** The 3.9 V arming threshold kept blocking flights. The owner asked for a
   2 V limit, which was refused: it is well below a LiPo's safe range. The compromise is to arm at
   3.8 V or more at rest, and to land if the in-flight voltage stays below 3.0 V for 1 s. This
   allows for the hover sag of about 3.6 V seen in g2-hover-01.
2. **Hover drift (g2-hover-01, g4-01).** Hover setpoints carry velocity only. With them the drone
   drifted forward about 0.3 m in 20 s. In g4-01 that tripped the 0.30 m fence before tracking
   started.
3. **Position hold.** The host now sends firmware position setpoints. The reference starts at the
   arming point, and tracking moves it by the commanded velocity, which is already limited in
   speed and displacement. g2-hover-02 then held within about ±0.04 m after the takeoff transient.
4. **Runaway estimate (g4-02).** The Kalman position estimate ran away while the drone was on the
   ground. The fence correctly refused lift-off.
5. **First pass (g4-03).** g4-03 passed g4-score: kp 0.5, settle 2.1 s, maximum hold error
   0.094 m. Tracking ended after 35 s when the tag bearing exceeded 10°, and the drone landed by
   itself.
6. **Start check (g4-04).** g4-04 started at 0.80 m, inside the deadband. It "passed" without
   moving, so a start check (0.90 ± 0.05 m) was added to g4-score.
7. **Gain change.** The owner wanted a quicker approach and chose kp 1.0 with a 0.03 m deadband.
   The 0.10 m/s, 0.2 m/s² and 0.20 m caps did not change.
8. **g4-05.** It held for 40 s with zero mean error, but started 1 mm outside the start check.
9. **g4-06.** It settled in 1.6 s, then the operator landed it after 18.7 s of tracking, short of
   the 20 s hold.

The owner then froze the work for the presentation. That decision drops three consecutive passes,
a hardware radio-loss test, and a 0.5 m setpoint demo. Results, plots and limitations are in
[g4/RESULTS.md](g4/RESULTS.md).

Open items:

- Tracking ends after about 35–45 s on the bearing limit. This is probably yaw drift, but yaw is
  not logged.
- Nothing has been done about the stream freeze; it can still happen in any flight.
- Radio loss and killing the host process have not been tested in flight.

## Status

Frozen on 2026-12-01 for the presentation. G4 has one formal pass (g4-03) and two runs that
narrowly miss it (g4-05 and g4-06). See [g4/RESULTS.md](g4/RESULTS.md).
