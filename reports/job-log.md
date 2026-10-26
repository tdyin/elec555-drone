# Job log

Format from [DEVELOPMENT_PLAN §6](../docs/DEVELOPMENT_PLAN.md): job ID / date / config or revision / evidence / result / next action.

Software-only jobs are checked off when their acceptance test is met by software evidence. Their hardware-dependent prerequisites are still open. Each must be repeated once real data exists, as the plan's dependency columns state. No hardware job is checked off.

Revision: working tree on top of `0ea07b2` (second session, uncommitted at time of logging). Environment: Linux x86_64, Python 3.13.9, packages per `requirements-lock.txt`. Full suite: `.venv/bin/python -m pytest -q` → 149 passed.

| Job | Date | Config / revision | Evidence | Result | Next action |
| --- | --- | --- | --- | --- | --- |
| B02 | 2026-10-26 | `0ea07b2`+ | `tests/test_recording.py`: 300-frame round-trip keeps IDs, dimensions, encoding, timestamps, settings, drop counts; truncated index/PNG, interrupted, malformed, escaping paths rejected | Pass | Record real AI-deck frames once A06 passes |
| B06 | 2026-10-26 | `0ea07b2`+ | `tests/test_geometry.py`: known poses (front, off-center, yaw ±35°, roll) recover translation within 1%; distortion applied once; resize preserves depth/range; corner-order regression; `test_pipeline.py` depth vs range separation | Pass | Verify with measured calibration (B04) and real target (B01) |
| B07 | 2026-10-26 | `0ea07b2`+, `configs/ranging.json` | `tests/test_pipeline.py`: clipped, wrong ID, nonpositive/nonfinite pose, small footprint, poor reprojection, ambiguous pose, duplicate, size mismatch rejected; invalid results expose null depth; no stale reuse | Pass | Threshold sensitivity on real data (B09/B10) |
| C01 | 2026-10-26 | `0ea07b2`+, synthetic demo recording | 30 s `simulate-live --fps 30 --detector-delay-ms 150 --assumed-receive-delay-ms 30`: 900 received, 197 processed, 702 skipped, max pending 1, 0 errors, out-of-order 0; status samples valid 11 / invalid 10 / stale 39. `tests/test_live.py` covers slot, age policy, classification | Pass (simulation) | Repeat on the live AI-deck stream; C02 must replace the assumed 30 ms bound with a measured one |
| F02 | 2026-10-26 | `0ea07b2`+, `configs/control.json` | `tests/test_controller.py`: too near/far, deadband, speed/acceleration bounds, displacement budget, invalid/stale/unknown-age estimates, envelope and bearing limits, closed-loop replay | Pass | Tune gain/acceleration after F01 and D-series flight response |
| F03 | 2026-10-26 | `0ea07b2`+, `configs/control.json` | `tests/test_supervisor.py`: full DISARMED→…→DISARMED sequence, abort, link/positioning/battery/boundary faults, operator-enabled TRACK only after 0.5 s freshness, vision-loss hold/land, no auto-resume, flicker regression | Pass | Hardware fault tests F05-F07 with the D02 command path |

## Not checked, and why

| Job | Software status | Missing acceptance evidence |
| --- | --- | --- |
| A01-A06, B01, B03, B08, B09, D01-D05, F05-F09, R01-R02 | None or not applicable | Physical hardware, flights, or real datasets |
| B04 | Fit + held-out validation implemented (`calibrate`) | Real checkerboard images at stream resolution (B03) |
| B05 | Detector and overlays work on rendered images | Representative recorded views of the printed target (B01) |
| B10 | Report generator implemented | G1 dataset (B09) and gate decision |
| C03 | Replay logs; stale and processing-exception handling | Frozen-frame, disconnect, and reconnect injection |
| F01 | `CameraMount` type refuses unverified mounts | Measured transform and props-off sign test |
| F04 | Coordinator with mock sink and stall replay | Props-off hardware integration |
