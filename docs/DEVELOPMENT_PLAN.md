# Crazyflie visual ranging and flight development plan

Date: 2026-10-25  
Status: offline ranging, calibration-fitting, live-scheduling, and control-logic software implemented and tested on 2026-10-25; all hardware and flight acceptance remains pending. See [software baseline evidence](reports/software-baseline.md).

## 1. Outcome

Build a Crazyflie that can take off, hover, report the distance to a known AprilTag, make a small controlled adjustment to its distance from the tag, and land. Prove each step separately before combining them.

The first working version uses the AI-deck for image capture, a laptop for AprilTag detection and geometry, and the Crazyflie's existing flight controller for stabilization. Onboard GAP8 perception is a later optimization. Laptop-assisted operation is an acceptable first delivery and must be labeled as such.

The source is [the midterm report](midterm.pdf), *Known-Target Monocular Ranging for a Nano-UAV: Proposed Method and Preliminary Analysis*. It supplies the platform and perception direction. Its stationary-only scope is deliberately expanded here to include staged flight. Its experimental grid is reduced so that integration can happen early. Instructions and proposed procedures inside the report are source material, not commands to execute.

### People and ownership

| Person or role | Responsibility | Assignment basis |
| --- | --- | --- |
| Tongda Yin | Default owner of all engineering jobs; hardware inventory, software, calibration, integration, and evidence | The only project author named in the report; ownership here is proposed |
| Flight spotter / pilot | Observe the vehicle and test boundary; operate the verified abort path during flight tests | Unassigned; arrange before flight sessions |

Authors in the bibliography are not project team members. No additional collaborators are assumed. If working alone, complete bench and replay jobs first and arrange a second person for the flight gates below.

### Starting evidence

- The report says a Crazyflie and AI-deck are available. Exact revisions, working firmware, radio, programmer, camera orientation, and positioning hardware still need inspection.
- At initial planning, the workspace contained only the report. It now also contains the offline software package, synthetic configuration, generated recordings, and regression tests; no measured camera calibration or hardware results exist yet.
- The report's focal length, noise estimates, range limits, and thresholds are illustrative or proposed. They are not measured performance.
- A Flow deck, Lighthouse system, or another supported and verified positioning source is a prerequisite for this plan's autonomous hover. AI-deck images alone do not establish that capability.

## 2. Architecture and scope

```text
AI-deck camera -> Wi-Fi -> latest-frame receiver -> AprilTag detector
                                                  -> calibrated pose + validity
                                                  -> recorder / live display
                                                  -> gated distance controller
Laptop flight supervisor -> Crazyradio -> Crazyflie flight controller
Positioning source ---------------------> onboard state estimator
```

Use one owner for flight commands. The vision worker must never block the command scheduler. Keep only the newest unprocessed image for live control; recording may use a separate bounded queue and must count its drops. Camera and radio links are distinct failure sources.

The first control experiment adjusts **one horizontal axis only**, with a stationary target centered in view and fixed vehicle heading. Altitude and lateral stability come from the verified positioning system. Do not infer forward clearance from a downward sensor. Do not add object following, automatic target searching, obstacle avoidance, neural depth models, or custom attitude control to the first version.

Depth `Z_camera = t_z` and Euclidean range `norm(t)` are separate outputs. Camera axes and body axes are also separate. Establish the camera-to-body mounting transform before using visual measurements to produce motion. The simple width estimate `fx * tag_width / pixel_width` is a diagnostic baseline for near-front-facing views; pose-based depth is the control candidate.

## 3. Gates and proposed acceptance targets

These are engineering targets to test, not claims about the hardware. Change them only with a recorded reason and new validation. Reducing the operating envelope or enlarging the tag is preferable to quietly accepting unreliable measurements.

| Gate | Required evidence | What it unlocks |
| --- | --- | --- |
| G0: hardware ready | Correctly identified hardware; repeatable radio and camera startup; matching firmware versions recorded; no resets during a 5-minute bench run | Calibration and perception development |
| G1: stationary ranging | At 0.5, 0.75, and 1.0 m, front-facing, three independently repositioned captures of 100 frames each: valid rate at least 95% in every placement; placement MAE at most 5 cm; placement 95th-percentile absolute error at most 10 cm | Live perception integration |
| G2: flight platform | Three takeoff-hover-land trials with vision commands disabled; 30-second hover at nominal 0.4 m height; remain within a marked 0.5 m horizontal radius and 0.15 m height deviation, checked against external video/marks | In-flight observation |
| G3: perception during hover | Three 30-second observation runs within the G1 envelope: valid rate at least 90%, no unexplained depth jumps over 15 cm for a stationary relative setup, at least 10 fresh valid estimates/s on average, measured end-to-end image age p95 at most 200 ms | Limited visual feedback, after fault tests |
| G4: distance control demo | Three consecutive runs starting near 0.9 m, requesting 0.75 m: settle within ±0.10 m within 10 s, remain there for 20 s, then land; independently check start/end distance and behavior with video/fixture references | First working drone delivery |

G3's jump check needs external motion evidence: real drone displacement is not a perception outlier. If the vehicle cannot stay sufficiently still, compare against observed motion and tighten the hover setup before diagnosing the detector.

G4 also requires all fault tests in jobs F04-F07 below to pass. Stay within the verified range and field of view throughout the maneuver. Use a clear indoor test area and a mounted target, never a person holding the target near the flight path.

### Initial control limits

- Begin at no more than 0.10 m/s horizontal command and 0.20 m total commanded displacement from the start. Set acceleration limits from bench/replay checks and measured flight response before G4.
- Start with a ±0.05 m control deadband, proportional control, and no integral term. Tune only after measurement quality is established.
- Treat a measurement older than 600 ms as stale (raised from 250 ms on 2026-12-01: C02 measured a 310 ms capture-to-receive bound and 140-250 ms frame spacing on the JPEG streamer; at the 0.10 m/s cap this is at most 6 cm of unobserved motion). Require a verified capture-to-host clock mapping or a conservative measured age bound; time since reception alone is insufficient.
- If the target becomes invalid, stop requesting translation immediately; maintain stabilized hold only while positioning and the command link remain healthy. After 1 s without recovery, request landing through the verified command path. Require 0.5 s of continuously fresh valid estimates plus explicit operator re-enable before resuming visual control.
- Radio loss or a dead laptop cannot be fixed by sending a laptop landing command. Test the installed firmware's local timeout behavior with props removed, and provide a verified onboard fallback if controlled landing on link loss is required. Do not assume a watchdog lands the vehicle.
- Operator abort, low battery, invalid positioning, and boundary violations override visual control. Record actual battery thresholds and estimator-health checks for the installed hardware before flight; do not invent universal values.

Bitcraze documents different timeout behavior for low-level and high-level command paths, including possible motor shutdown. Choose and test one command path explicitly. [Commander framework](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/sensor-to-control/commanders_setpoints/)

## 4. Small, testable jobs

A04 is checked on real hardware evidence. The other checked boxes (B02, B06, B07, C01, F02, F03) are software-only jobs whose acceptance test passed on 2026-10-26; evidence is in [the job log](../reports/job-log.md). Their hardware-dependent prerequisites remain open, so repeat them on real data when those land. **Owner: Tongda Yin unless stated otherwise.** Estimates are focused work hours, excluding procurement, charging, environment repair, and waiting for lab access. Split a job further if it cannot finish in one working session. A job is done only when its acceptance evidence is saved.

### A. Establish a working hardware baseline

Keep propellers removed for powered bench setup and fault testing. Reinstall them only for the separately gated flight sessions.

| Done | ID | Job / deliverable | Depends on | Hours | Acceptance test |
| --- | --- | --- | --- | --- | --- |
| [ ] | A01 | Photograph and inventory drone, AI-deck revision, camera, radio, batteries, charger, programmer, and positioning decks in `docs/hardware.md` | None | 1 | Every item is marked present/absent/untested; camera direction and deck orientation are visible; missing prerequisites have an acquisition or borrowing action |
| [ ] | A02 | Verify deck stacking, connector alignment, sensor visibility, attachment security, and total installed mass | A01 | 1 | Mount matches hardware documentation; no camera/flow sensor obstruction or loose parts; record compatibility checks and photo |
| [ ] | A03 | Establish the host toolchain and pin versions in `docs/setup.md` | A01 | 2 | Client sees the radio; selected AI-deck toolchain starts; OS/architecture and exact firmware/example versions recorded; recovery method identified before any flashing |
| [x] | A04 | Connect to Crazyflie and record battery, estimator, deck detection, and link telemetry | A02, A03 | 1 | Two minutes of timestamped logs without reset; detected decks match inventory; reconnect succeeds three times |
| [ ] | A05 | Run a supported camera streaming example with matching GAP8/ESP32 firmware | A03, A04 | 3 | Save 100 consecutive decoded images at known dimensions and encoding; a printed arrow confirms orientation and mirroring; no persistent corruption |
| [ ] | A06 | Run camera and radio together and document startup/shutdown order | A05 | 1 | Five-minute bench run passes G0; log reconnects, resets, image gaps, and telemetry gaps; repeat after power cycle |

The current official AI-deck setup describes a JTAG programmer and an Ubuntu-based workflow. This workspace is on macOS; A03 must prove the chosen USB/build path or move hardware setup to an available supported Linux machine. Do not spend days diagnosing an unverified host setup. Do not mix firmware from different streaming examples. [AI-deck getting started](https://www.bitcraze.io/documentation/tutorials/getting-started-with-aideck/)

### B. Make camera measurements trustworthy

| Done | ID | Job / deliverable | Depends on | Hours | Acceptance test |
| --- | --- | --- | --- | --- | --- |
| [ ] | B01 | Print and rigidly mount one matte `tag36h11` target; record ID and measured detection-corner side length in meters | A01 | 1 | Verify print scaling with ruler/calipers in both axes; record measurement uncertainty and photograph; start near 10 cm, enlarge if measured pixel footprint is inadequate |
| [x] | B02 | Implement frame recording and replay with metadata | A06 | 3 | Save and replay 300 frames; IDs, dimensions, encoding, timestamps, settings, and drop counts survive; truncated input is rejected rather than misdecoded |
| [ ] | B03 | Collect camera calibration images at the actual stream resolution | B02 | 2 | At least 25 sharp varied checkerboard views covering center/edges and tilt; reserve at least 5 separate views for validation; record measured square spacing |
| [ ] | B04 | Fit and save intrinsics/distortion with held-out validation | B03 | 2 | Held-out RMS reprojection error target ≤1 px; inspect residuals near edges; save per-view errors, calibration image IDs, dimensions, and settings; investigate failures before use |
| [ ] | B05 | Implement AprilTag detection and corner overlays | B01, B02 | 2 | Correct ID and consistent corner order on representative recorded views; wrong-ID and no-tag images produce no usable target; save overlays |
| [x] | B06 | Implement front-facing width depth and planar pose depth | B04, B05 | 3 | Synthetic known poses recover depth within 1% without image noise; off-center and yawed fixtures check corner ordering, meters, and separate depth/range outputs; resize test preserves depth within numerical tolerance |
| [x] | B07 | Add explicit validity and rejection reasons | B06 | 2 | Fixtures reject clipped tags, wrong ID, negative/nonfinite depth, tiny footprint, poor reprojection, and ambiguous pose; invalid measurements never reuse an old depth as fresh |
| [ ] | B08 | Build an independent stationary distance fixture | B01, B04 | 2 | Mark camera-reference positions at 0.5/0.75/1.0 m; document optical-center offset, board alignment, and uncertainty; target reference uncertainty ≤1 cm or disclose and improve it |
| [ ] | B09 | Capture the compact G1 validation dataset | B07, B08 | 2 | Nine placements ×100 frames, with target/camera repositioned between replicates; settings and references logged; keep all failed frames |
| [ ] | B10 | Generate accuracy and availability report | B09 | 2 | Report placement MAE, bias, p95 error, valid rate, and rejection counts; G1 passes or a specific failed condition blocks progression; zero-valid placements show unavailable error, not zero |

For B06, use either raw corners with camera intrinsics and distortion in the pose solver, or corrected pixel corners with the corresponding intrinsics and zero distortion. Do not correct distortion twice. Match the planar solver's required object-point order exactly and examine both pose candidates.

For B07, the report's 16 px footprint, 2 px reprojection RMS, and 0.25 px candidate-error difference are starting points for experiments. Also test the shortest visible edge and foreshortening; horizontal width alone is insufficient. Reject uncertain poses from control until evidence supports their use. Reprojection error is a consistency check, not an independent accuracy measurement.

### C. Make the live pipeline predictable

| Done | ID | Job / deliverable | Depends on | Hours | Acceptance test |
| --- | --- | --- | --- | --- | --- |
| [x] | C01 | Implement latest-frame scheduling and a live status display | B07 | 2 | Artificially slow detection for 30 s; processing skips old frames instead of growing an unbounded queue; display distinguishes valid, invalid, and stale |
| [ ] | C02 | Measure capture-to-use latency and clock mapping | C01 | 3 | Use a visible timed change plus synchronized instrumentation/video to bound stream delay; log receive, processing, and use times separately; report p50/p95/max age and uncertainty |
| [ ] | C03 | Implement replayable logs and failure injection | C02 | 2 | Replay tag loss, frozen frames, out-of-order frames, delay, and disconnect; stale/frozen data never appears newly valid; reconnect does not auto-enable motion |
| [ ] | C04 | Freeze a validated camera/perception configuration | B10, C03 | 2 | Ten-minute bench run meets the G3 rate/age targets; record CPU load, memory, drops, calibration hash, and settings; failed latency gate keeps control disabled |

Prefer raw/lossless images for initial calibration. If transport requires JPEG, calibrate and validate the actual deployed image path and record its quality setting. Any resolution, crop, mirror, lens, or mount change invalidates relevant calibration assumptions. Exposure changes require renewed motion-blur and availability checks.

### D. Prove flight without visual feedback

These jobs require Tongda plus the assigned spotter/pilot. Use the complete intended deck stack, charged batteries, propeller guards where compatible, and a clear bounded flight area. Do not hand-hold the drone during powered propeller tests.

| Done | ID | Job / deliverable | Depends on | Hours | Acceptance test |
| --- | --- | --- | --- | --- | --- |
| [ ] | D01 | Verify positioning readiness and record flight preconditions | A06 | 2 | Selected positioning source is detected and responds correctly to measured translations/heights; record floor/light suitability, estimator health checks, and battery limits; no usable source means flight work is blocked |
| [ ] | D02 | Select one command API; implement command ownership and operator abort | D01 | 3 | Props-off logs show expected axes/units and command cadence; a competing sender cannot silently take control; abort overrides all normal states; actual firmware response is documented |
| [ ] | D03 | Test takeoff, hold, and landing with vision disconnected from commands | D02 | 2 | One supervised low hover and landing completes; no uncontrolled drift, resets, or abnormal vibration; retain video and telemetry |
| [ ] | D04 | Repeat the baseline flight with camera streaming active | D03, C04 | 2 | Three trials pass G2; video supports position bounds; measure useful battery duration and reserve for landing with the installed stack |
| [ ] | D05 | Record tag estimates while hovering, with visual control still disabled | D04 | 2 | Three trials pass G3; compare motion/blur/failures against video and telemetry; stop here if freshness or availability fails |

Flow-based positioning depends on observable floor texture and appropriate geometry/lighting. Inspect the actual test floor and keep it unobstructed. [Flow deck guide](https://www.bitcraze.io/documentation/tutorials/getting-started-with-flow-deck/)

### F. Add bounded visual control

| Done | ID | Job / deliverable | Depends on | Hours | Acceptance test |
| --- | --- | --- | --- | --- | --- |
| [ ] | F01 | Measure camera-to-body transform and verify motion sign | B06, D02 | 2 | Props-off fixture tests moving the camera toward/away from target predict the correct body-axis command; rotated/misaligned camera configuration fails validation |
| [x] | F02 | Implement distance controller as a pure, replayable function | F01, C03 | 2 | Tests cover too near/far, deadband, velocity/acceleration bounds, displacement budget, invalid estimates, and no motion outside the calibrated envelope |
| [x] | F03 | Implement flight states and measurement-age supervision | F02, D02 | 3 | Tests cover DISARMED → READY → TAKEOFF → HOLD → TRACK → LAND → DISARMED, plus fault/abort exits; no transition to TRACK without operator enable and healthy prerequisites |
| [ ] | F04 | Integrate controller with a mock command sink, then props-off hardware | F03, C04 | 2 | Full replay runs at chosen command cadence; detector stalls cannot stop supervision; command bounds and target-loss response match the configured limits |
| [ ] | F05 | Verify camera/vision failure response with live radio | F04 | 2 | Props-off tests cover camera disconnect, repeated frozen image, processing exception, and target removal; translation cancels and landing state activates as specified; recovery requires re-enable |
| [ ] | F06 | Verify laptop/radio-loss and positioning/battery fault behavior | F04 | 3 | Props-off tests kill host process and disconnect radio; record actual local firmware response separately from host fault handling; inject invalid position and low-battery telemetry; unresolved behavior blocks G4 |
| [ ] | F07 | Perform supervised loss-of-target landing from a stationary hover | F05, F06, D05 | 2 | With positioning/radio healthy, hide the tag while stationary; vehicle holds then lands as designed, without translation or automatic resumption; spotter verifies override |
| [ ] | F08 | Enable one small distance adjustment and tune conservatively | F07 | 2 | Near 0.9 m, request 0.75 m; remain within speed/displacement limits; no repeated oscillation or target leaving view; land after the trial and review logs before repeating |
| [ ] | F09 | Repeat the complete acceptance demo | F08 | 2 | Three consecutive runs pass G4; save configuration, logs, independent distance checks, and video for every run, including prior failed attempts |

The first controller regulates camera-axis depth only when the measured mounting transform and fixed-heading setup make that compatible with the permitted body motion. If this is not true, transform target position into the control frame and redefine the setpoint explicitly; do not just map `t_z` to a forward command.

### R. Make the result reproducible

| Done | ID | Job / deliverable | Depends on | Hours | Acceptance test |
| --- | --- | --- | --- | --- | --- |
| [ ] | R01 | Write a one-page startup, preflight, run, abort, and shutdown checklist | F09 | 1 | Includes exact versions/configuration and failure indicators; rehearse from cold boot without relying on terminal history |
| [ ] | R02 | Freeze a release and concise results report | R01 | 2 | Clean environment replays a saved dataset and regenerates metrics; record passed gates, failed conditions, limits, and laptop dependency; link demo evidence |

## 5. Optional work after the drone works

These jobs do not block the first working drone. Do not move them ahead of a failing core gate.

| Done | ID | Job | Depends on | Hours | Acceptance test |
| --- | --- | --- | --- | --- | --- |
| [ ] | O01 | Characterize yaw at 15° and 30° at 0.75 m | R02 | 2 | Three repositioned captures per angle; report availability and error for width and pose estimators separately |
| [ ] | O02 | Characterize one dimmer and one brighter lighting condition | R02 | 2 | Repeat at 0.75 m with settings recorded; use a lux meter if claiming illuminance values; otherwise label conditions descriptively |
| [ ] | O03 | Establish whether a forward ToF reference exists and aligns with the target backing | R02, A01 | 2 | Document sensor axis, offset, footprint, and timestamp relation; skip comparison if the only range channel faces downward |
| [ ] | O04 | Compare aligned ToF with visual ray-plane intersection | O03 | 3 | Positive nongrazing intersections on the same surface only; surveyed depth remains independent reference; explain residuals and uncertainty |
| [ ] | O05 | Build and run a minimal GAP8 camera/communication application | R02 | 3 | Repeatable build/flash; image and small result packet reach host; record baseline memory and timing |
| [ ] | O06 | Time-box a detector feasibility experiment on GAP8 | O05 | 4 | Record actual build blockers, memory, and latency on fixed frames; choose continue, simplify, or retain host detection; a written no-go is a useful result |
| [ ] | O07 | Validate one optimized/embedded candidate on the frozen dataset | O06 | 4 | Same validity/accuracy checks as host baseline; separate onboard compute, transfer, and total delay; no flight use until relevant gates are repeated |

O06 is an investigation, not a promise to port AprilTag in four hours. If a full port is feasible, create a separate measured backlog for detector dependencies, allocation, arithmetic, pose solving, transport, and integration. Porting a desktop detector and pose library to GAP8 may become a project of its own.

## 6. Evidence and interfaces

Create the following as jobs produce them; these files do not exist merely because they are listed here:

```text
docs/hardware.md              inspected hardware and missing prerequisites
docs/setup.md                 pinned versions, flashing/recovery, startup
configs/                      camera, target, calibration, flight limits
src/drone_ranging/acquisition/ recording, replay, latest-frame slot; live transport pending
src/drone_ranging/perception/  detection, geometry, validity
src/drone_ranging/control/     controller, supervisor, mount, mock sink; radio command adapter pending
tests/                        geometry, replay, state/fault tests
data/calibration/             images and calibration metadata
data/bench/                   independent reference measurements + frames
data/flights/                 telemetry, commands, vision, video references
reports/                      gate results and release report
```

Each vision record should contain frame ID, capture time if available, host receive/use times, clock/age uncertainty, tag ID, dimensions, calibration/config IDs, corner coordinates, pose/depth/range, reprojection error, validity, and rejection reason. Represent invalid numeric outputs as unavailable, never as zero distance.

Each control record should contain command time, referenced frame ID, measurement age, flight state, estimator/link health, battery status, requested and bounded command, and reason for any override. Keep reference distance and placement ID in the bench dataset independently of visual estimates.

For each finished job, record `job ID / date / config or revision / evidence path / pass or fail / next action`. Software tests can run without the drone; hardware acceptance requires actual recorded hardware evidence. Never check off a hardware job because a mock passed.

## 7. Order, budget, and recovery decisions

Work in this order: **A → B → C → D → F → R**. B01 and preparation of the test fixture can happen while hardware access is unavailable. D01-D02 can proceed after A while perception is being developed, but flight integration still respects the listed dependencies. Do not assign calendar dates until hardware availability and the deadline are known.

The 36 core jobs total **73 focused hours**, plus procurement/environment delays and integration contingency. Budget an additional 25-40% for calibration retakes, firmware recovery, and failed flight gates (roughly 91-102 hours in total, excluding external delays). These are planning estimates, not delivery promises. The seven optional jobs add 20 estimated hours; a full embedded port would need its own estimate.

| If this happens | Next action |
| --- | --- |
| No reliable positioning source | Continue stationary vision; obtain/borrow a compatible source before autonomous flight. Label the stationary milestone incomplete relative to the flight goal |
| Camera stream fails after one focused setup session | Check hardware/firmware pairing, power, programmer, and known-good vendor example; use a supported host before writing custom firmware |
| Detection fails at 1 m | Improve target print/lighting/focus, increase physical target size, or narrow the validated range; update measured tag size and repeat G1 |
| Range has consistent bias | Recheck printed corner spacing, camera model, scaling/cropping, and reference origin before adding filters |
| Video is too old or variable | Remove queues, reduce processing cost, measure transport delay; retest changed resolution/encoding; keep visual control disabled until freshness passes |
| Hover fails before vision is enabled | Diagnose positioning, mass, propellers, battery, vibration, and estimator configuration; do not tune vision to compensate |
| Tag loss is common in flight | Reposition the target/camera, improve exposure/lighting, enlarge the tag, or reduce motion; validate again in observation mode |
| GAP8 port becomes expensive | Keep laptop perception and finish the flying demo; report the onboard feasibility result separately |
| Time runs short | Drop O01-O07 first, then shorten the demo maneuver while preserving tests. Do not remove failure handling or relabel stationary ranging as a working flight system |

## 8. Immediate next session

Software progress: B02/B05/B06/B07 and B10 now have tested offline implementations; B04 has calibration loading/scaling, and C03 has replayable logs. Added on 2026-10-25 (second session): B04 checkerboard fitting with held-out validation (`calibrate`); C01 latest-frame slot, measurement-age policy, live worker/status, and `simulate-live`; F02 bounded controller; F03 supervisor; F04 coordinator against a mock sink; F01 mount transform type that refuses unverified mounts. B02, B06, B07, C01, F02, and F03 are checked off on software evidence ([job log](../reports/job-log.md)); all other boxes remain open because they need hardware, real data, or unfinished fault injection. Hardware session 2026-10-26 (props off, read-only): the Crazyflie 2.1 (firmware 2025.09.1) and Crazyradio work, and the A04 link/telemetry/reconnect checks pass. A deck-detection fault was fixed by reseating the pins. All three decks (AI-deck, Multi-ranger, Flow deck v2) are now detected and **A04 passed** with the full stack. Firmware was then updated to release 2026.10 (STM32/nRF51 2026.08, AI-deck ESP32 NanoCockpit 2026.10), and A04 passed again. The AI-deck WiFi is up. The GAP8 streamer still needs the JTAG programmer's USB-B cable. Mass is 38 g, near the 42 g recommended limit. See [setup.md](setup.md), [hardware.md](hardware.md), and the [job log](../reports/job-log.md). See [README.md](README.md) for the runnable demo and [the software baseline report](reports/software-baseline.md) for evidence and remaining work.

1. Complete A01-A02: inspect what is actually on the desk and record missing items.
2. Prove host/radio access with A03-A04 before changing firmware.
3. Get one real camera frame with A05, then pass the combined G0 bench run.
4. Print/measure the target and start recording data. Do not start the GAP8 detector port yet.

## References

- [Midterm report](midterm.pdf), Tongda Yin, pp. 1-4: platform, known-target geometry, proposed experiments, and explicit absence of measured results.
- [Bitcraze AI-deck setup](https://www.bitcraze.io/documentation/tutorials/getting-started-with-aideck/): host/programmer requirements and compatible streaming firmware workflow.
- [Bitcraze Flow deck guide](https://www.bitcraze.io/documentation/tutorials/getting-started-with-flow-deck/): positioning setup and floor limitations.
- [Bitcraze commander framework](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/sensor-to-control/commanders_setpoints/): setpoint ownership and timeout behavior.

Official documentation checked on 2026-10-25. Pin the actual installed versions during A03; documentation on a moving branch is not proof of the installed firmware's behavior.
