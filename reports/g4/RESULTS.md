# G4 results (frozen 2026-12-01)

Closed-loop distance control in flight. A Crazyflie 2.x with an AI-deck camera and a Flow deck v2
starts about 0.9 m from a 160 mm AprilTag and is commanded to 0.75 m. The criterion is to settle
within ±0.10 m within 10 s, hold for 20 s, then land. All distances below are the camera's own
measurements. The tape and side-video check is separate.

Scored with `drone-ranging g4-score data/flight/<run>`. Plots come from `scripts/plot_g4.py`.

## Outcome

**One run meets the full G4 criterion (g4-03).** Two later runs showed the same control
performance but each misses one formal condition:

- **g4-05** started at 0.849 m, 1 mm outside the 0.90 ± 0.05 m start check. It then held 40 s
  within tolerance.
- **g4-06** settled in 1.6 s but was landed by the operator after 18.7 s of tracking, before the
  20 s hold was complete. Every measurement after settling was within ±0.10 m.

The plan asked for three consecutive passes. That was not attempted, because the owner chose to
freeze after this session.

![depth vs time](g4-depth.png)

## All attempts

| Run | kp (1/s) | Start depth (m) | Settle (s) | Hold max \|err\| (m) | Hold mean err (m) | Tracked (s) | Ended by | g4-score |
|---|---|---|---|---|---|---|---|---|
| g4-01 | 0.5 | – | – | – | – | 0 | forward drift tripped the 0.30 m fence (velocity-only hold) | never tracked |
| g4-02 | 0.5 | – | – | – | – | 0 | Kalman estimate ran away on the ground; the fence refused lift-off | never tracked |
| **g4-03** | 0.5 | 0.908 | **2.1** | **0.094** | +0.014 | 35.3 | vision lost (bearing > 10°) | **PASS** |
| g4-04 | 0.5 | 0.796 | 0.0 | 0.055 | +0.029 | 41.4 | operator land | fail: start inside the deadband (invalid start) |
| g4-05 | 1.0 | 0.849 | 0.0* | 0.099 | 0.000 | 44.6 | vision lost (bearing > 10°) | fail: start 1 mm outside the check |
| g4-06 | 1.0 | 0.919 | **1.6** | 0.092 (15 s) | +0.001 | 18.7 | operator land (too early) | fail: hold 18.7 s < 20 s |

\* For g4-05, 0.849 m is already within ±0.10 m of 0.75 m, so it counts as settled at 0 s.
Its approach and overshoot are still visible in the plot.

g4-06 passes if the hold window is shortened to 15 s: settle 1.6 s, max error 0.092 m, mean error
+0.001 m, largest gap between valid measurements 0.1 s.

## Key numbers

- **Approach:** speed is capped at 0.10 m/s. With kp 1.0 the move from 0.92 m to 0.75 m takes
  about 2.5 s. Undershoot reaches about 0.71 m (4 cm), then the distance settles. With kp 0.5
  (g4-03) the approach took about 3 s with no undershoot.
- **Steady-state hold:** mean error is between 0.000 and +0.014 m across g4-03/05/06. The peak
  error stays under 0.10 m.
- **Ranging pipeline:**
  - JPEG QVGA stream at about 7 fps
  - calibration: 490 views, held-out RMS 0.42 px
  - tag detection 209/211 frames at flight distance (f06-tagcheck-01)
  - capture-to-receive delay bound 310 ms (C02), with measurement age limit 0.6 s
  - in g4-06, 509/509 frames were processed with 0 errors (p50 24 ms, max 38 ms)
- **Hover hold (figure below):**
  - With velocity-only hover setpoints, the drone drifted forward about 0.24 m in 22 s
    (g2-hover-01).
  - With firmware position setpoints anchored at the arming point, there is a takeoff transient
    of about 0.12 m, after which the drone holds within about ±0.04 m (g2-hover-02).

![hover drift](hover-drift.png)

## Safety behaviour shown on hardware

- **Props-off fault tests** (f06-vis-06/07): tag loss, a stale or frozen stream, leaving the
  range envelope, and the direction sign each produced the expected stop-and-land.
- **During flights:** twice tracking ended on the bearing limit (`vision_lost`) and the vehicle
  landed by itself (g4-03, g4-05). The fence caught the drift in g4-01. The fence refused lift-off
  on a runaway position estimate in g4-02.
- **Before every flight:** `fly` refuses to start unless a camera frame arrives within 5 s. This
  catches a frozen GAP8 streamer, or a laptop that is not on the drone's WiFi.
- **Battery:** arming needs at least 3.8 V at rest. In flight the drone lands if the voltage stays
  below 3.0 V for 1 s.

## Limitations (stated honestly)

- **One formal G4 pass, not three consecutive.** g4-05 and g4-06 each miss the formal criterion
  on one condition, as described above.
- **The gain changed between runs.** kp 0.5 with deadband 0.05 m was used for g4-01 to g4-04, and kp 1.0 with deadband 0.03 m for g4-05 and g4-06.
  The other limits were unchanged: 0.10 m/s, 0.2 m/s², 0.20 m displacement.
- **Tracking stops after about 35–45 s.** The tag bearing wanders by a few degrees throughout
  (SD 2.5–3.8° per run) with no steady trend. g4-03 and g4-05 ended on fast swings across 10°:
  −2.7° to +12.0° in the last 5 s of g4-03, and +5.0° to −12.0° in the last 4 s of g4-05. The
  Flow y estimate stayed within about ±3 cm, far less than the ~20 cm of sideways motion a 15°
  swing at 0.75 m would need, so a heading excursion is the likely cause. Yaw is not logged, so
  this is unconfirmed. (Corrected 2026-12-03: an earlier version described a slow drift past 10°.)
- **The AI-deck stream still freezes** (upstream issue #150). Only a power cycle recovers it. The
  freeze rate during flights was not measured.
- **Not tested on hardware:** radio loss during flight, and killing the host process during
  flight. These are covered by unit tests and props-off tests only.
- **Ground truth:** distances are the camera's measurements. An independent tape or side-video
  check of the flights has not been reduced to numbers.
- **The motion is small and hard to see.** Within the safety caps the vehicle tilts only about 1°.
