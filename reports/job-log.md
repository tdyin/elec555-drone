# Job log

Format from [DEVELOPMENT_PLAN §6](../docs/DEVELOPMENT_PLAN.md): job ID / date / config or revision / evidence / result / next action.

Software-only jobs are checked off when their acceptance test is met by software evidence. Their hardware-dependent prerequisites are still open. Each must be repeated once real data exists, as the plan's dependency columns state. A04 is checked off on real bench evidence; no flight gate has passed. See the [development log](development-log.md) for the chronological narrative through 2026-10-26.

Revision: working tree on top of `0ea07b2` (second session, uncommitted at time of logging). Environment: Linux x86_64, Python 3.13.9, packages per `requirements-lock.txt`. Full suite: `.venv/bin/python -m pytest -q` → 149 passed.

Subsequent checkpoints: software committed as `4c7364c`, hardware tooling/evidence as `711ba23`; both pushed to `origin/main` on 2026-10-26. Latest validation at that checkpoint: **155 tests passed**, with no broken requirements. The rows below preserve the earlier experiments as well as later acceptance results.

| Job | Date | Config / revision | Evidence | Result | Next action |
| --- | --- | --- | --- | --- | --- |
| B02 | 2026-10-26 | `0ea07b2`+ | `tests/test_recording.py`: 300-frame round-trip keeps IDs, dimensions, encoding, timestamps, settings, drop counts; truncated index/PNG, interrupted, malformed, escaping paths rejected | Pass | Record real AI-deck frames once A06 passes |
| B06 | 2026-10-26 | `0ea07b2`+ | `tests/test_geometry.py`: known poses (front, off-center, yaw ±35°, roll) recover translation within 1%; distortion applied once; resize preserves depth/range; corner-order regression; `test_pipeline.py` depth vs range separation | Pass | Verify with measured calibration (B04) and real target (B01) |
| B07 | 2026-10-26 | `0ea07b2`+, `configs/ranging.json` | `tests/test_pipeline.py`: clipped, wrong ID, nonpositive/nonfinite pose, small footprint, poor reprojection, ambiguous pose, duplicate, size mismatch rejected; invalid results expose null depth; no stale reuse | Pass | Threshold sensitivity on real data (B09/B10) |
| C01 | 2026-10-26 | `0ea07b2`+, synthetic demo recording | 30 s `simulate-live --fps 30 --detector-delay-ms 150 --assumed-receive-delay-ms 30`: 900 received, 197 processed, 702 skipped, max pending 1, 0 errors, out-of-order 0; status samples valid 11 / invalid 10 / stale 39. `tests/test_live.py` covers slot, age policy, classification | Pass (simulation) | Repeat on the live AI-deck stream; C02 must replace the assumed 30 ms bound with a measured one |
| F02 | 2026-10-26 | `0ea07b2`+, `configs/control.json` | `tests/test_controller.py`: too near/far, deadband, speed/acceleration bounds, displacement budget, invalid/stale/unknown-age estimates, envelope and bearing limits, closed-loop replay | Pass | Tune gain/acceleration after F01 and D-series flight response |
| F03 | 2026-10-26 | `0ea07b2`+, `configs/control.json` | `tests/test_supervisor.py`: full DISARMED→…→DISARMED sequence, abort, link/positioning/battery/boundary faults, operator-enabled TRACK only after 0.5 s freshness, vision-loss hold/land, no auto-resume, flicker regression | Pass | Hardware fault tests F05-F07 with the D02 command path |

## Hardware session 2026-10-26 (props off, read-only)

| Job | Date | Config / revision | Evidence | Result | Next action |
| --- | --- | --- | --- | --- | --- |
| A03 | 2026-10-26 | Linux x86_64, `cflib==0.1.34`, Crazyflie firmware 2025.09.1 CLEAN, nRF51 2025.02 | [docs/setup.md](../docs/setup.md): radio and USB detected, versions pinned, recovery method identified | Partial — host/radio pass; AI-deck toolchain not started (no AI-deck detected) | Set up the GAP8/ESP32 toolchain once the AI-deck is fitted |
| A04 | 2026-10-26 | same; `hw-check --duration-s 120 --reconnects 3` | [a04-2026-10-26-summary.json](a04-2026-10-26-summary.json); full telemetry in `data/bench/a04-2026-10-26/` (not versioned) | **Not passed.** 1201/1201 samples per block over 120 s, 0 resets, 0 connection losses, 0 gaps, 3/3 reconnects (≈4 s each), link quality ≥99.9%, ping p95 ≤7.6 ms. Fails only because there is no A01 inventory to compare against and **0 decks** are detected | Fit the AI-deck and positioning deck, finish A01, rerun with `--expect-decks` |
| A04 | 2026-10-26 12:55 | firmware 2025.09.1, `cflib==0.1.34`; `hw-check --power-cycle-first --duration-s 120 --reconnects 3 --expect-decks bcAI,bcFlow2,bcMultiranger,bcZRanger2` | [a04-2026-10-26-full-stack-summary.json](a04-2026-10-26-full-stack-summary.json); telemetry in `data/bench/a04-2026-10-26-full-stack/` | **Pass.** 1201/1201 samples per block over 119.9 s, 0 resets, 0 connection losses, 0 gaps; 3/3 reconnects (4.1-4.3 s, same firmware and decks); link quality min 97.5% / mean 99.8%; ping p95 ≤8.2 ms; 3 decks, all boot self-tests OK. Inventory = owner-reported stack, pending A01 photos. Battery was charging over USB (4.09 to 4.11 V), so voltage is not a flight value | D01 sensor verification; A05 needs a JTAG programmer and firmware choice |
| A04 (rerun) | 2026-10-26 13:45 | firmware 2026.08 (release 2026.10), same command and deck list | [a04-2026-10-26-fw2026.10-summary.json](a04-2026-10-26-fw2026.10-summary.json) | **Pass** on the updated firmware: 1201 samples per block, 0 resets/losses/gaps, 3/3 reconnects (3.7-3.9 s), link quality min 99.1%, ping p95 ≤6.8 ms, 3 decks with self-tests OK | — |
| A03 (firmware) | 2026-10-26 13:40 | `cfloader flash firmware-cf2-2026.10.zip -w radio://0/80/2M` | [setup.md](../docs/setup.md) and session flash log | STM32 and nRF51 updated to 2026.08, AI-deck ESP32 updated to NanoCockpit 2026.10. First warm-boot attempt failed without writing; the second succeeded | Flash GAP8 with JTAG |
| A05 | 2026-10-26 | ESP32 NanoCockpit 2026.10 | `aideck-nanocockpit` WiFi visible at full signal; `CPX External router initialized` | Not passed — GAP8 streamer not flashed (Olimex present, USB-B cable missing); no images yet | Flash the streamer, then save 100 frames with a printed arrow |
| A05 (flash attempts) | 2026-10-27/28 | Olimex ARM-USB-TINY-H (`15ba:002a`) + ARM-JTAG-20-10; `bitcraze/aideck:3.8.1`; streamer SHA-256 matches [setup.md](../docs/setup.md) | `data/bench/a05-flash-2026-10-27/flash.log`, `flash-retry.log` (not versioned) | **Not passed; nothing written.** Both attempts: `JTAG scan chain interrogation failed: all ones`, then only failed reads (no erase or write reached). A tap-agnostic scan at 100 kHz also found no device. At the same time the Crazyflie answered over USB and radio with `deck.bcAI = 1`, so the deck had power. Fault isolated to the JTAG cable path (header choice, orientation, seating, or adapter). Side note: `deck.bcFlow2 = 0` in that session (was 1 on 2026-10-26). Third scan (2026-10-28, drone freshly powered, radio link up, all 3 decks detected including `bcFlow2 = 1`): still no device on the JTAG chain. After the plug was flipped, then reseated with pin 1 at the outer end per Bitcraze's reference photo: still none. Plug moved to the ESP32 (NINA) JTAG header: also none. The Olimex manual gives a 2.0-5.0 V target range | Measure VREF through the adapter (expect a few volts at 20-pin pins 1-2 vs 4) and check the ribbon; suspect the programmer chain |
| A02 | 2026-10-26 | — | Owner-reported mass 38 g | Partial — about 4 g under the 42 g recommended maximum; connector/obstruction checks and photo pending | Photos |
| A01 | 2026-10-26 | — | [docs/hardware.md](../docs/hardware.md): software-observable items and owner reports | Not passed — photos and physical inspection missing; AI-deck, Multi-ranger, and Flow deck v2 now detected | Physical inventory |
| A01 (photos) | 2026-10-26 | `84c9b0d` photos | [docs/hardware.md](../docs/hardware.md) and `photo/` (6 views + scale) | **Not passed (one item open).** All items marked present/absent/untested; camera direction and deck orientation visible (camera at Crazyflie front, +X; deck arrows forward); missing USB-B cable has an action. AI-deck revision not legible | Photograph the AI-deck silkscreen to read its revision |
| A02 (photos) | 2026-10-26 | `84c9b0d` photos | [docs/hardware.md](../docs/hardware.md#orientation-and-stack-from-photos), [scale photo](../photo/weight.jpeg) | **Not passed (one item open).** Stack order matches Bitcraze guidance; camera lens, flow sensor, and up-ranger unobstructed; headers look seated; mass 38 g with battery and props (1 g resolution). Battery lead loops under the back-left (M3) propeller arc | Secure the battery lead, rephotograph; then A01/A02 can be checked off |

Deck fault (afternoon): with both decks reported fitted, 6 remote reboots gave 0 detected decks. Four showed `Memory error: wrong header ID`; two showed no 1-wire device. The firmware stops enumerating at the first unreadable deck memory. Likely cause: intermittent 1-wire contact. Isolation procedure: [hardware.md](../docs/hardware.md#deck-detection-fault-2026-10-26). Evidence: `data/bench/a04-2026-10-26-decks/` (not versioned).

Resolved 12:50: after reseating, 6/6 boots detect 3 decks (AI, Multi-ranger, Flow v2) with self-tests OK.

Incident: the first contact stalled because the firmware did not answer memory-subsystem requests, over both radio and USB. A remote STM32 power cycle (motors off) fixed it, and it has not recurred in 8 connections. Details are in [setup.md](../docs/setup.md).

## Not checked, and why

| Job | Software status | Missing acceptance evidence |
| --- | --- | --- |
| A01-A03, A05-A06, B01, B03, B08, B09, D01-D05, F05-F09, R01-R02 | A03 tooling partially established; A04 passed (see above) | Physical inspection, GAP8 setup, camera acquisition, flights, or real datasets |
| B04 | Fit + held-out validation implemented (`calibrate`) | Real checkerboard images at stream resolution (B03) |
| B05 | Detector and overlays work on rendered images | Representative recorded views of the printed target (B01) |
| B10 | Report generator implemented | G1 dataset (B09) and gate decision |
| C03 | Replay logs; stale and processing-exception handling | Frozen-frame, disconnect, and reconnect injection |
| F01 | `CameraMount` type refuses unverified mounts | Measured transform and props-off sign test |
| F04 | Coordinator with mock sink and stall replay | Props-off hardware integration |
