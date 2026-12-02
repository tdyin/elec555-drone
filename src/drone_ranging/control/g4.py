"""Score a flight log against gate G4 (camera-measured; video/tape check is separate).

G4: from tracking enable, settle within +-tolerance of the setpoint within ``settle_s`` and
stay there for ``hold_s``, then land. "Stay there" means every valid camera depth in the hold
window is within tolerance, the vehicle is in TRACK throughout, and no gap between valid
measurements exceeds ``max_gap_s`` (a stale-stream landing therefore fails the run).
"""
from __future__ import annotations

from pathlib import Path
import json


def load_rows(log_dir: Path) -> list[dict]:
    with open(Path(log_dir) / "flight.jsonl") as f:
        return [json.loads(line) for line in f if line.strip()]


def score(rows: list[dict], *, setpoint_m: float = 0.75, tolerance_m: float = 0.10,
          settle_s: float = 10.0, hold_s: float = 20.0, max_gap_s: float = 1.0,
          start_m: float = 0.90, start_tolerance_m: float = 0.05) -> dict:
    track = [i for i, r in enumerate(rows) if r["state"] == "TRACK"]
    if not track:
        return {"pass": False, "reason": "never_tracked"}
    t0 = rows[track[0]]["time_s"]
    # The first continuous TRACK segment.
    end = track[0]
    while end + 1 < len(rows) and rows[end + 1]["state"] == "TRACK":
        end += 1
    segment = rows[track[0]:end + 1]
    t_end = segment[-1]["time_s"]
    samples = [(r["time_s"], r["depth_m"]) for r in segment
               if r.get("measurement_valid") and r.get("depth_m") is not None]
    start_depth = samples[0][1] if samples else None
    result = {"track_start_s": t0, "track_duration_s": round(t_end - t0, 2),
              "track_end_reason": rows[end + 1]["reason"] if end + 1 < len(rows) else "log_ended",
              "start_depth_m": start_depth, "valid_samples": len(samples)}

    settled_at = None
    for t, _ in samples:
        if t - t0 > settle_s:
            break
        window = [(tt, z) for tt, z in samples if t <= tt <= t + hold_s]
        if t + hold_s > t_end or not window:
            break
        times = [t] + [tt for tt, _ in window] + [t + hold_s]
        gaps = max(b - a for a, b in zip(times, times[1:]))
        if all(abs(z - setpoint_m) <= tolerance_m for _, z in window) and gaps <= max_gap_s:
            settled_at = t
            errs = [z - setpoint_m for _, z in window]
            result.update(settle_time_s=round(t - t0, 2), hold_max_abs_err_m=round(max(map(abs, errs)), 4),
                          hold_mean_err_m=round(sum(errs) / len(errs), 4), hold_max_gap_s=round(gaps, 2),
                          hold_samples=len(window))
            break
    start_ok = start_depth is not None and abs(start_depth - start_m) <= start_tolerance_m
    landed = any(r["state"] == "DISARMED" and r.get("reason") == "landed"
                 for r in rows[end + 1:])
    result["landed"] = landed
    if not start_ok:
        # g4-04: started at 0.80 m, inside the deadband, so "settled" in 0 s without moving.
        result.update({"pass": False, "reason": "start_not_near_0.9m"})
    elif settled_at is None:
        result.update({"pass": False, "reason": "did_not_settle_and_hold"})
    elif not landed:
        result.update({"pass": False, "reason": "no_clean_landing"})
    else:
        result.update({"pass": True, "reason": "ok"})
    return result
