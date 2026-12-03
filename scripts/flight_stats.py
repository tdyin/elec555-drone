"""In-flight statistics quoted in manuscript/manuscript.tex, recomputed from data/flight.

From the repository root: `.venv/bin/python scripts/flight_stats.py`.
Pass/fail comes from `drone-ranging g4-score`; this adds stream continuity, measurement
availability and age, deadband use, hold and undershoot figures, bearing behaviour, and the
camera-versus-odometry checks (scale, setpoint lag, phase margin).
"""
from __future__ import annotations

import bisect
import json
import math
import statistics
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from drone_ranging.control.g4 import score  # noqa: E402

FLIGHT = ROOT / "data" / "flight"
SETPOINT_M = 0.75
SESSIONS = ["g4-01", "g4-02", "g4-03", "g4-04", "g4-05", "g4-06"]
TRACKED = ["g4-03", "g4-04", "g4-05", "g4-06"]
APPROACH_S = 6.0  # window for the scale fit and the lag estimate
OVERSHOOT_S = 8.0  # window for the undershoot and where the reference stopped
LAG_T_S, AGE_S = 0.55, 0.41  # first-order lag and median age bound used for the phase margins


def load(run: str) -> tuple[list[dict], dict]:
    folder = FLIGHT / run
    with open(folder / "flight.jsonl") as f:
        rows = [json.loads(line) for line in f if line.strip()]
    with open(folder / "summary.json") as f:
        return rows, json.load(f)


def track_segment(rows: list[dict]) -> list[dict]:
    """The first continuous run of TRACK rows, which is what the G4 scorer examines."""
    start = next((i for i, r in enumerate(rows) if r["state"] == "TRACK"), None)
    if start is None:
        return []
    end = start
    while end + 1 < len(rows) and rows[end + 1]["state"] == "TRACK":
        end += 1
    return rows[start:end + 1]


def first_valid_per_frame(rows: list[dict]) -> list[dict]:
    """One row per distinct camera frame: its first valid control reading."""
    first: dict[int, dict] = {}
    for r in rows:
        if r.get("measurement_valid") and r.get("depth_m") is not None:
            first.setdefault(r["frame_id"], r)
    return list(first.values())


def linfit(xs: list[float], ys: list[float]) -> tuple[float, float]:
    """Least-squares slope of ys on xs and the RMS residual."""
    mx, my = statistics.fmean(xs), statistics.fmean(ys)
    slope = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sum((x - mx) ** 2 for x in xs)
    rms = math.sqrt(statistics.fmean([(y - my - slope * (x - mx)) ** 2 for x, y in zip(xs, ys)]))
    return slope, rms


def interpolate(times: list[float], values: list[float], t: float) -> float:
    i = bisect.bisect_right(times, t) - 1
    if i < 0:
        return values[0]
    if i + 1 >= len(times):
        return values[-1]
    return values[i] + (values[i + 1] - values[i]) * (t - times[i]) / (times[i + 1] - times[i])


def phase_margin_deg(kp: float, lag_s: float, delay_s: float) -> float:
    """Phase margin of kp * exp(-s*delay) / (s * (lag*s + 1))."""
    lo, hi = 1e-3, 100.0
    for _ in range(200):  # unit-gain crossover by bisection; the gain falls monotonically
        w = (lo + hi) / 2
        lo, hi = (w, hi) if kp / (w * math.hypot(1.0, w * lag_s)) > 1 else (lo, w)
    w = (lo + hi) / 2
    return 90.0 - math.degrees(math.atan(w * lag_s) + w * delay_s)


def stream_stats(rows: list[dict], summary: dict) -> dict:
    """Session length, frame counts, processing time, and the longest wait for a new frame."""
    camera = summary.get("camera") or {}
    last, last_t, max_gap = None, rows[0]["time_s"], 0.0
    for r in rows:
        received = (r.get("vision") or {}).get("received")
        if received is not None and received != last:
            if last is not None:
                max_gap = max(max_gap, r["time_s"] - last_t)
            last, last_t = received, r["time_s"]
    return {"duration_s": rows[-1]["time_s"] - rows[0]["time_s"],
            "received": camera.get("received"), "processed": camera.get("processed"),
            "errors": camera.get("errors"), "p50_ms": camera.get("processing_p50_ms"),
            "max_ms": camera.get("processing_max_ms"), "max_new_frame_gap_s": max_gap}


def tracking_stats(rows: list[dict], seg: list[dict]) -> dict:
    """Availability, age, deadband use, spread, hold window, undershoot and bearing."""
    t0 = seg[0]["time_s"]
    used = [r for r in seg if r.get("measurement_rejection") is None]
    frames = first_valid_per_frame(seg)
    ages = [r["measurement_age_s"] for r in used]
    late = [r for r in frames if r["time_s"] - t0 >= 5.0]
    early = [r for r in frames if r["time_s"] - t0 <= OVERSHOOT_S]
    lowest = min(early, key=lambda r: r["depth_m"])
    out = {"ticks": len(seg), "used": len(used),
           "rejected": dict(Counter(r["measurement_rejection"] for r in seg
                                    if r.get("measurement_rejection"))),
           "stale_age_ticks": sum((r.get("vision") or {}).get("reason") == "stale_age" for r in seg),
           "frames": len(frames),
           "ambiguous_frames": sum(r["vision"]["reason"] == "valid_orientation_ambiguous"
                                   for r in frames),
           "age_median_s": statistics.median(ages), "age_max_s": max(ages),
           "deadband_ticks": sum(r.get("control_reason") == "in_deadband" for r in seg),
           "limited_by": dict(Counter(n for r in seg for n in r.get("limited_by") or [])),
           "start_depth_m": frames[0]["depth_m"],
           "mean_after_5s_m": statistics.fmean(r["depth_m"] for r in late),
           "sd_after_5s_cm": 100 * statistics.stdev(r["depth_m"] for r in late),
           "max_dev_after_5s_cm": 100 * max(abs(r["depth_m"] - SETPOINT_M) for r in late),
           "min_depth_first_8s_m": lowest["depth_m"], "min_depth_at_s": lowest["time_s"] - t0}

    # The G4 hold window, if any: mean absolute deviation and distinct frames inside it.
    result = score(rows)
    if "settle_time_s" in result:
        start = t0 + result["settle_time_s"]
        window = [r for r in seg if r.get("measurement_valid") and r.get("depth_m") is not None
                  and start <= r["time_s"] <= start + 20.0]
        out.update(hold_settle_s=result["settle_time_s"], hold_readings=len(window),
                   hold_frames=len({r["frame_id"] for r in window}),
                   hold_mean_cm=100 * statistics.fmean(r["depth_m"] - SETPOINT_M for r in window),
                   hold_mean_abs_cm=100 * statistics.fmean(abs(r["depth_m"] - SETPOINT_M)
                                                           for r in window))

    # Bearing: spread, trend, and the swing over the last 5 s of tracking.
    bearing = [(r["time_s"] - t0, math.degrees(math.atan2(t[0], t[2]))) for r in frames
               if (t := (r.get("vision") or {}).get("translation_m"))]
    end = bearing[-1][0]
    tail = [b for b in bearing if b[0] >= end - 5.0]
    lo, hi = min(tail, key=lambda b: b[1]), max(tail, key=lambda b: b[1])
    lateral = [r["telemetry"]["y_m"] for r in seg if (r.get("telemetry") or {}).get("y_m") is not None]
    lateral_tail = [r["telemetry"]["y_m"] for r in seg
                    if (r.get("telemetry") or {}).get("y_m") is not None and r["time_s"] - t0 >= end - 5.0]
    out.update(bearing_sd_deg=statistics.stdev(b for _, b in bearing),
               bearing_trend_deg_per_s=linfit([t for t, _ in bearing], [b for _, b in bearing])[0],
               last5s_bearing_min=f"{lo[1]:.1f} deg at {lo[0]:.1f} s",
               last5s_bearing_max=f"{hi[1]:.1f} deg at {hi[0]:.1f} s",
               lateral_range_cm=(100 * min(lateral), 100 * max(lateral)),
               last5s_lateral_range_cm=(100 * min(lateral_tail), 100 * max(lateral_tail)))
    return out


def odometry_stats(rows: list[dict], seg: list[dict]) -> dict:
    """Camera depth against Flow-deck displacement, and how odometry followed the setpoint."""
    odo = [r for r in rows if (r.get("telemetry") or {}).get("x_m") is not None]
    odo_t, odo_x = [r["time_s"] for r in odo], [r["telemetry"]["x_m"] for r in odo]
    ref = [r for r in rows if (r.get("setpoint") or {}).get("x") is not None]
    ref_t = [r["time_s"] for r in ref]
    seg = [r for r in seg if (r.get("telemetry") or {}).get("x_m") is not None
           and (r.get("setpoint") or {}).get("x") is not None]
    t0, x0 = seg[0]["time_s"], seg[0]["telemetry"]["x_m"]
    frames = [r for r in first_valid_per_frame(seg) if r["time_s"] - t0 <= APPROACH_S]

    # Scale: camera depth against odometry interpolated d seconds before each read.
    fits = {}
    for k in range(13):
        d = 0.05 * k
        fits[d] = linfit([interpolate(odo_t, odo_x, r["time_s"] - d) - x0 for r in frames],
                         [r["depth_m"] for r in frames])
    best_d = min(fits, key=lambda d: fits[d][1])
    within_04 = [fits[d][0] for d in fits if d <= 0.4 + 1e-9]

    # Lag: time shift that best aligns odometry with the absolute setpoint. The setpoint history
    # includes the hold before tracking, so every shift uses the same samples.
    approach = [r for r in seg if r["time_s"] - t0 <= APPROACH_S]
    best_shift, best_mse = 0.0, math.inf
    for k in range(41):
        shift = 0.05 * k
        errors = []
        for r in approach:
            i = bisect.bisect_right(ref_t, r["time_s"] - shift) - 1
            if i >= 0:
                errors.append((ref[i]["setpoint"]["x"] - r["telemetry"]["x_m"]) ** 2)
        if errors and statistics.fmean(errors) < best_mse:
            best_shift, best_mse = shift, statistics.fmean(errors)

    # First-order lag T from (setpoint - odometry) = T * velocity while moving.
    num = den = 0.0
    for i in range(5, len(approach) - 5):
        a, b = approach[i - 5], approach[i + 5]
        v = (b["telemetry"]["x_m"] - a["telemetry"]["x_m"]) / (b["time_s"] - a["time_s"])
        if abs(v) >= 0.01:
            num += v * (approach[i]["setpoint"]["x"] - approach[i]["telemetry"]["x_m"])
            den += v * v

    # Undershoot split. The target is anchored on odometry: the position at tracking onset plus
    # the first reading's error. The reference started from the arming anchor, which differed.
    early = [r for r in seg if r["time_s"] - t0 <= OVERSHOOT_S]
    target_x = x0 + first_valid_per_frame(seg)[0]["depth_m"] - SETPOINT_M
    ref_stop = max(r["setpoint"]["x"] for r in early)
    odo_peak = max(r["telemetry"]["x_m"] for r in early)
    return {"scale_slope_d0": fits[0.0][0], "scale_rms_d0_cm": 100 * fits[0.0][1],
            "scale_best_delay_s": best_d, "scale_slope_best": fits[best_d][0],
            "scale_rms_best_cm": 100 * fits[best_d][1],
            "scale_slope_range_d0_to_0.4": (min(within_04), max(within_04)), "scale_n": len(frames),
            "setpoint_lag_shift_s": best_shift, "setpoint_lag_T_s": num / den if den else None,
            "hold_offset_at_onset_cm": 100 * (x0 - (seg[0]["setpoint"]["x"]
                                                    - seg[0]["commanded_displacement_m"])),
            "ref_stop_past_target_cm": 100 * (ref_stop - target_x),
            "odometry_past_ref_cm": 100 * (odo_peak - ref_stop)}


def fmt(d: dict) -> str:
    def one(v):
        if isinstance(v, float):
            return f"{v:.4g}"
        if isinstance(v, tuple):
            return "(" + ", ".join(one(x) for x in v) + ")"
        return str(v)
    return ", ".join(f"{k} {one(v)}" for k, v in d.items())


def main() -> int:
    sessions = {}
    print("Stream, per session")
    for run in SESSIONS:
        rows, summary = load(run)
        sessions[run] = stream_stats(rows, summary)
        print(f"  {run}: {fmt(sessions[run])}")
    s = list(sessions.values())
    print(f"  total: {sum(x['duration_s'] for x in s):.1f} s, "
          f"{sum(x['processed'] for x in s)}/{sum(x['received'] for x in s)} frames processed, "
          f"{sum(x['errors'] for x in s)} errors, p50 {min(x['p50_ms'] for x in s):.1f}-"
          f"{max(x['p50_ms'] for x in s):.1f} ms, max {max(x['max_ms'] for x in s):.1f} ms, "
          f"longest wait for a new frame {max(x['max_new_frame_gap_s'] for x in s):.2f} s")

    tracked = {}
    print("Tracking segments")
    for run in TRACKED:
        rows, _ = load(run)
        seg = track_segment(rows)
        tracked[run] = {**tracking_stats(rows, seg), **odometry_stats(rows, seg)}
        t = tracked[run]
        print(f"  {run}: {fmt(t)}")
        print(f"         in deadband {100 * t['deadband_ticks'] / t['ticks']:.0f}% of ticks")
    t = list(tracked.values())
    frames, ambiguous = sum(x["frames"] for x in t), sum(x["ambiguous_frames"] for x in t)
    ticks, used = sum(x["ticks"] for x in t), sum(x["used"] for x in t)
    rejected = Counter()
    for x in t:
        rejected.update(x["rejected"])
    print(f"  total: {frames} distinct valid frames, {ambiguous} ambiguous "
          f"({100 * ambiguous / frames:.1f}%); used {used}/{ticks} ticks "
          f"({100 * used / ticks:.1f}%); rejected {dict(rejected)}; "
          f"stale_age ticks {sum(x['stale_age_ticks'] for x in t)}; "
          f"age max {max(x['age_max_s'] for x in t):.3f} s")
    print(f"Phase margin at T={LAG_T_S} s, age bound {AGE_S} s: "
          + ", ".join(f"kp {kp}: {phase_margin_deg(kp, LAG_T_S, AGE_S):.1f} deg" for kp in (0.5, 1.0)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
