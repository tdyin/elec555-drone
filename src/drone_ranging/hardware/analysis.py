"""Pure analysis of Crazyflie bench telemetry (plan job A04); testable without hardware."""
from __future__ import annotations

import numpy as np

DECK_PARAMS = ("bcAI", "bcActiveMarker", "bcBuzzer", "bcDWM1000", "bcFlow", "bcFlow2",
               "bcLedRing", "bcLighthouse4", "bcLoco", "bcMultiranger", "bcOA", "bcUSD",
               "bcZRanger", "bcZRanger2")
POSITIONING_DECKS = {"bcFlow", "bcFlow2", "bcLighthouse4", "bcLoco", "bcDWM1000"}
BOOT_BANNER = "is up and running"


def detected_decks(deck_params: dict[str, str | int]) -> list[str]:
    return sorted(name for name, value in deck_params.items() if int(value) != 0)


def analyze_telemetry(samples: list[dict], *, period_s: float, gap_factor: float = 3.0) -> dict:
    """Summarize one log block's samples.

    Each sample has ``fw_ms`` (firmware tick, ms since boot), ``host_ns`` (host
    monotonic receive time), and logged variables. A firmware tick that decreases
    is a reset. A gap is an interval longer than ``gap_factor`` periods.
    """
    if not samples:
        return {"samples": 0, "duration_s": 0.0, "firmware_span_s": None, "expected_samples": 0,
                "completeness": 0.0, "resets": 0, "reset_indices": [], "gaps": [],
                "host_interval_p50_ms": None, "host_interval_max_ms": None}
    fw = np.array([s["fw_ms"] for s in samples], np.int64)
    host = np.array([s["host_ns"] for s in samples], np.int64)
    fw_dt = np.diff(fw)
    host_dt = np.diff(host) / 1e9
    resets = [int(i + 1) for i in np.flatnonzero(fw_dt < 0)]
    threshold = gap_factor * period_s
    gaps = [{"after_index": int(i), "host_gap_s": float(host_dt[i]),
             "firmware_gap_s": float(fw_dt[i] / 1e3)}
            for i in np.flatnonzero((host_dt > threshold) | (fw_dt > threshold * 1e3))]
    duration = float((host[-1] - host[0]) / 1e9)
    expected = duration / period_s + 1
    return {
        "samples": len(samples), "duration_s": duration,
        "firmware_span_s": float((fw[-1] - fw[0]) / 1e3) if not resets else None,
        "expected_samples": round(expected), "completeness": len(samples) / expected,
        "resets": len(resets), "reset_indices": resets, "gaps": gaps,
        "host_interval_p50_ms": float(np.median(host_dt) * 1e3) if len(host_dt) else None,
        "host_interval_max_ms": float(host_dt.max() * 1e3) if len(host_dt) else None,
    }


def series_stats(samples: list[dict], name: str) -> dict | None:
    values = np.array([s[name] for s in samples if s.get(name) is not None], np.float64)
    if not len(values):
        return None
    return {"min": float(values.min()), "max": float(values.max()),
            "mean": float(values.mean()), "first": float(values[0]), "last": float(values[-1])}


def evaluate_a04(*, duration_target_s: float, telemetry: dict, connection_lost: int,
                 boot_banners_during_run: int, reconnects: list[dict], reconnects_required: int,
                 decks: list[str], expected_decks: list[str] | None) -> dict:
    """Apply plan job A04 acceptance; an unknown inventory cannot pass."""
    checks = {
        "two_minute_log": telemetry["duration_s"] >= duration_target_s,
        "no_reset": telemetry["resets"] == 0 and boot_banners_during_run == 0,
        "no_connection_loss": connection_lost == 0,
        "no_telemetry_gaps": not telemetry["gaps"],
        "reconnects": (len(reconnects) >= reconnects_required
                       and all(r["ok"] for r in reconnects[:reconnects_required])),
        "decks_match_inventory": None if expected_decks is None else sorted(decks) == sorted(expected_decks),
    }
    notes = []
    if expected_decks is None:
        notes.append("No inventory supplied (A01 incomplete); deck check not performed")
    if not POSITIONING_DECKS & set(decks):
        notes.append("No positioning deck detected; autonomous flight (D01) is blocked")
    if "bcAI" not in decks:
        notes.append("AI-deck not detected; camera work (A05) is blocked")
    return {"pass": all(v is True for v in checks.values()), "checks": checks, "notes": notes}
