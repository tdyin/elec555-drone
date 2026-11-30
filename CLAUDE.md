# elec555-drone — notes for Claude

Monocular AprilTag ranging on a Crazyflie 2.x (AI-deck camera + Flow deck v2), with closed-loop distance control.
Python package `drone_ranging` in `src/`; gates and job IDs (G0–G4, A01…F07) are defined in `docs/DEVELOPMENT_PLAN.md`.

## Goal and deadline
- Deadline 2026-12-02. Target: gate G4 — start ~0.9 m from the tag, command 0.75 m, settle within ±0.10 m in 10 s, hold 20 s, land.
- Decision (2026-11-30): fly on the JPEG streamer as-is. A stream freeze makes tag data stale and the supervisor must stop motion and land; failed attempts are retried and the freeze rate is reported honestly. No more firmware work (LARICS UDP route rejected).
- Fallback if flight fails: bench closed-loop demo (real camera + controller, command sink not driving motors).

## Safety rules (non-negotiable)
- **Claude never runs anything that can spin motors.** Flight commands (`drone-ranging fly`, anything sending setpoints/takeoff) are run by the user in their own terminal — the abort key needs a real TTY, and a spotter must be present. These are denied in `.claude/settings.json`.
- Bench hardware commands (flash, power-cycle recovery, `aideck-record`, `hw-check`, `nmcli`, any cflib/radio use) need the user's confirmation each time, with props off and JTAG unplugged.
- Power-cycle recovery (`hardware/aideck_recovery.py`) is bench-only. Never in flight: it cuts power to the vehicle.
- Do not skip props-off fault tests (tag loss, stale frames, abort key, radio loss) before closed-loop flight.
- Flight limits: 0.10 m/s max speed, 0.20 m max displacement from start, target on a stand.
- Harness rules match command text only; real safety lives in the flight code (typed confirmation, limits, land on stale data / link loss).

## Commands
- Tests: `.venv/bin/python -m pytest -q` (~16 s). Run before every commit.
- CLI: `.venv/bin/drone-ranging <demo|replay|record-images|calibrate|simulate-live|hw-check|print-tag|print-checkerboard|aideck-record>`
- Record stream: `.venv/bin/drone-ranging aideck-record --output data/bench/<dir> --frames 100` (see `docs/setup.md` for recovery flags).
- Manual recovery after a freeze (bench only):
  `.venv/bin/python -c "from drone_ranging.hardware.aideck_recovery import PowerCycleRecovery; PowerCycleRecovery('radio://0/80/2M/E7E7E7E7E7','192.168.4.1',wifi_connection='Auto WiFi streaming example')()"`
- Flash GAP8: `~/.local/share/cfclient-venv/bin/cfloader flash <bin> deck-bcAI:gap8-fw -w radio://0/80/2M`

## Current hardware state
- GAP8 runs a patched wifi-img-streamer: JPEG, QVGA 324x244, pipelined capture, 50 ms frame delay, ~7 fps.
  Image: `~/Dev/aideck-streamer-build/out/jpeg-d50.bin` (build tree is a copy of `~/Dev/aideck-gap8-examples-2026.10.2`; vendor copy untouched).
- Rollback image: `~/Dev/aideck-ota/aideck_gap8_wifi_img_streamer_with_ap-2026.10.2.bin`.
- Stream still freezes randomly (upstream aideck-gap8-examples #150): sessions of <1 s to ~60 s. Only a Crazyflie power cycle recovers it.
- Laptop joins the deck AP (192.168.4.1) on wlp2s0; internet via USB tether.
- Camera calibration must be done in the deployed mode (JPEG QVGA).

## Conventions
- After each hardware session, update `reports/development-log.md` and `reports/job-log.md`.
- Bench recordings go in `data/bench/<job>-<desc>/`.
- `README.md` and `docs/DEVELOPMENT_PLAN.md` are partly stale (README says recorder untested on hardware; plan mentions macOS — machine is Linux).
