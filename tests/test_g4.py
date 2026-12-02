from drone_ranging.control.g4 import score


def run(depths, dt=0.1, tail=("LAND", "DISARMED")):
    rows = [{"time_s": 0.0, "state": "HOLD", "reason": "holding", "depth_m": 0.9, "measurement_valid": True}]
    for i, z in enumerate(depths):
        rows.append({"time_s": 0.1 + i * dt, "state": "TRACK", "reason": "tracking",
                     "depth_m": z, "measurement_valid": z is not None})
    t = rows[-1]["time_s"]
    for k, state in enumerate(tail):
        rows.append({"time_s": t + 0.1 * (k + 1), "state": state,
                     "reason": "landed" if state == "DISARMED" else "operator_land",
                     "depth_m": None, "measurement_valid": False})
    return rows


def approach(n_settle, hold_n, final=0.76):
    return [0.9 - (0.9 - final) * i / n_settle for i in range(n_settle)] + [final] * hold_n


def test_passes_when_settled_held_and_landed():
    r = score(run(approach(40, 210)))
    assert r["pass"] and r["settle_time_s"] <= 10 and r["hold_max_abs_err_m"] <= 0.10


def test_fails_if_hold_too_short():
    r = score(run(approach(40, 150)))
    assert not r["pass"] and r["reason"] == "did_not_settle_and_hold"


def test_fails_on_long_measurement_gap():
    depths = approach(40, 210)
    depths[100:115] = [None] * 15  # 1.5 s without a valid measurement
    assert not score(run(depths))["pass"]


def test_fails_if_settles_too_late():
    assert not score(run([0.9] * 110 + approach(20, 210)))["pass"]  # stuck at 0.9 m for 11 s


def test_fails_if_out_of_tolerance_during_hold():
    depths = approach(40, 210)
    depths[150] = 0.62
    assert not score(run(depths))["pass"]


def test_fails_without_clean_landing():
    r = score(run(approach(40, 210), tail=("LAND",)))
    assert not r["pass"] and r["reason"] == "no_clean_landing"


def test_never_tracked():
    assert score([{"time_s": 0, "state": "HOLD", "reason": "x"}])["reason"] == "never_tracked"


def test_start_inside_deadband_is_not_a_valid_run():
    # g4-04: hovered at 0.80 m, so it "settled" instantly without moving.
    r = score(run([0.79] * 260))
    assert not r["pass"] and r["reason"] == "start_not_near_0.9m"
