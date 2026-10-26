import pytest

from drone_ranging.hardware.analysis import (analyze_telemetry, detected_decks, evaluate_a04,
                                             series_stats)


def rows(fw_ms, period_ns=100_000_000, **extra):
    return [{"fw_ms": t, "host_ns": i * period_ns, "pm.vbat": 4.0 - i * 0.01, **extra}
            for i, t in enumerate(fw_ms)]


def test_clean_stream():
    result = analyze_telemetry(rows(range(0, 2000, 100)), period_s=0.1)
    assert result["samples"] == 20 and result["resets"] == 0 and result["gaps"] == []
    assert result["completeness"] == pytest.approx(1.0) and result["firmware_span_s"] == 1.9


def test_reset_and_gap_detected():
    fw = [0, 100, 200, 50, 150, 900, 1000]
    samples = rows(fw)
    samples[-1]["host_ns"] += 1_000_000_000
    result = analyze_telemetry(samples, period_s=0.1)
    assert result["resets"] == 1 and result["reset_indices"] == [3]
    assert result["firmware_span_s"] is None
    assert [g["after_index"] for g in result["gaps"]] == [4, 5]


def test_empty_stream_and_stats():
    assert analyze_telemetry([], period_s=0.1)["samples"] == 0
    stats = series_stats(rows([0, 100, 200]), "pm.vbat")
    assert stats["min"] == pytest.approx(3.98) and stats["first"] == 4.0
    assert series_stats(rows([0]), "missing") is None


def test_decks():
    assert detected_decks({"bcAI": "1", "bcFlow2": "0", "bcLighthouse4": 1}) == ["bcAI", "bcLighthouse4"]


def evaluate(**overrides):
    args = dict(duration_target_s=118, connection_lost=0, boot_banners_during_run=0,
                reconnects=[{"ok": True}] * 3, reconnects_required=3,
                decks=["bcAI", "bcFlow2"], expected_decks=["bcFlow2", "bcAI"],
                telemetry=analyze_telemetry(rows(range(0, 120_100, 100)), period_s=0.1))
    return evaluate_a04(**{**args, **overrides})


def test_a04_acceptance():
    assert evaluate()["pass"] and evaluate()["notes"] == []
    assert not evaluate(connection_lost=1)["pass"]
    assert not evaluate(boot_banners_during_run=1)["checks"]["no_reset"]
    assert not evaluate(reconnects=[{"ok": True}, {"ok": False}, {"ok": True}])["pass"]
    assert not evaluate(reconnects=[{"ok": True}])["pass"]
    assert not evaluate(duration_target_s=200)["checks"]["two_minute_log"]
    mismatch = evaluate(expected_decks=["bcAI"])
    assert mismatch["checks"]["decks_match_inventory"] is False and not mismatch["pass"]


def test_unknown_inventory_and_missing_decks_cannot_pass():
    result = evaluate(decks=[], expected_decks=None)
    assert not result["pass"] and result["checks"]["decks_match_inventory"] is None
    assert len(result["notes"]) == 3
    assert evaluate(decks=[], expected_decks=[])["pass"]
