import pytest

from drone_ranging.hardware.latency import CYCLE, PERIOD_MS, delay_upper_bound_ms, page, summarize


def test_bound_is_time_since_latest_window_start_of_that_id():
    # ID 7 displayed during [slot*50, slot*50+50) for slots with slot % 60 == 7.
    slot = 1000 * CYCLE + 7
    start = slot * PERIOD_MS
    assert delay_upper_bound_ms(start + 130.0, 7) == pytest.approx(130.0)
    assert delay_upper_bound_ms(start + 10.0, 7) == pytest.approx(10.0)
    # Received while ID 9 is already showing: still measured from ID 7's window start.
    assert delay_upper_bound_ms(start + 2 * PERIOD_MS + 5, 7) == pytest.approx(105.0)


def test_bound_wraps_around_cycle():
    start = (500 * CYCLE + (CYCLE - 1)) * PERIOD_MS  # last ID of a cycle
    assert delay_upper_bound_ms(start + 3 * PERIOD_MS, CYCLE - 1) == pytest.approx(150.0)


def test_summary_suggests_rounded_bound_with_margin():
    s = summarize([80.0, 95.0, 141.0], 5)
    assert s["decoded"] == 3 and s["bound_ms"]["max"] == 141.0
    assert s["suggested_receive_delay_bound_ms"] == 170.0
    assert summarize([], 4) == {"frames": 4, "decoded": 0}


def test_page_embeds_all_ids():
    html = page().decode()
    assert "const CELLS=" in html and f"N={CYCLE}" in html
