"""Read-only Crazyflie bench check (plan job A04).

Connects, records identity/deck/battery parameters and timestamped telemetry, then
tests reconnects. It never sends setpoints, writes parameters, arms, or flashes.
``cflib`` is imported lazily so the rest of the package works without it.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from importlib.metadata import version
import math
from pathlib import Path
import threading
import time
from typing import Callable

from ..jsonio import dumps, write_json
from .analysis import (BOOT_BANNER, DECK_PARAMS, analyze_telemetry, detected_decks,
                       evaluate_a04, series_stats)

# A04 requires two minutes; allow for the first and last sample interval.
A04_MIN_DURATION_S = 119.0
HEALTH_VARS = ("pm.vbat", "pm.state", "pm.batteryLevel", "sys.canfly", "sys.isFlying",
               "sys.isTumbled", "supervisor.info", "radio.rssi", "radio.isConnected")
ATTITUDE_VARS = ("stateEstimate.roll", "stateEstimate.pitch", "stateEstimate.yaw",
                 "stateEstimate.z")
INFO_PARAMS = ("firmware.revision0", "firmware.revision1", "firmware.modified",
               "cpu.flash", "cpu.id0", "cpu.id1", "cpu.id2", "system.selftestPassed",
               "stabilizer.estimator", "stabilizer.controller", "pm.lowVoltage",
               "pm.criticalLowVoltage")


class ConnectionStalled(RuntimeError):
    pass


@dataclass
class _Session:
    """Connection-phase tracker used to diagnose stalls."""
    t0: float = field(default_factory=time.monotonic)
    phases: dict = field(default_factory=dict)
    console: list = field(default_factory=list)
    lost: list = field(default_factory=list)
    full: threading.Event = field(default_factory=threading.Event)
    failed: list = field(default_factory=list)

    def mark(self, name: str) -> None:
        self.phases.setdefault(name, round(time.monotonic() - self.t0, 3))


def _connect(uri: str, timeout_s: float, cache: Path):
    from cflib.crazyflie import Crazyflie
    cf = Crazyflie(rw_cache=str(cache))
    s = _Session()
    cf.link_established.add_callback(lambda _u: s.mark("link_established"))
    cf.connected.add_callback(lambda _u: s.mark("params_downloaded"))
    cf.fully_connected.add_callback(lambda _u: (s.mark("fully_connected"), s.full.set()))
    cf.connection_failed.add_callback(lambda _u, msg: (s.failed.append(msg), s.full.set()))
    cf.connection_lost.add_callback(lambda _u, msg: s.lost.append(
        {"t_s": round(time.monotonic() - s.t0, 3), "message": msg}))
    cf.console.receivedChar.add_callback(s.console.append)

    def packet(pk):
        if pk.port == 5:
            s.mark("log_toc_traffic")
        elif pk.port == 4:
            s.mark("memory_reply")
        elif pk.port == 2:
            s.mark("param_traffic")

    cf.packet_received.add_callback(packet)
    cf.open_link(uri)
    if not s.full.wait(timeout_s) or s.failed:
        cf.close_link()
        phase = ("connection failed: " + "; ".join(map(str, s.failed))) if s.failed else (
            "stalled waiting for memory subsystem reply (firmware likely stuck; power-cycle)"
            if "memory_reply" not in s.phases and "log_toc_traffic" in s.phases
            else "stalled during connection setup")
        raise ConnectionStalled(f"{phase}; phases={s.phases}")
    return cf, s


def _read_params(cf, names) -> dict:
    return {name: cf.param.get_value(name) for name in names}


def run_bench_check(uri: str, output: Path, *, duration_s: float = 120.0, period_ms: int = 100,
                    reconnects: int = 3, expected_decks: list[str] | None = None,
                    connect_timeout_s: float = 20.0, power_cycle_first: bool = False,
                    progress: Callable[[str], None] = print) -> dict:
    if duration_s <= 0 or not 10 <= period_ms <= 1000 or reconnects < 0:
        raise ValueError("Invalid duration, period, or reconnect count")
    import cflib.crtp
    cflib.crtp.init_drivers()
    output.mkdir(parents=True, exist_ok=False)
    incomplete = output / "INCOMPLETE"
    incomplete.write_text("Bench check has not finished; do not use partial results.\n")
    cache = output / "toc_cache"
    cache.mkdir()
    events: list[dict] = []
    started_wall = time.time()

    def event(kind: str, **data) -> None:
        events.append({"host_ns": time.monotonic_ns(), "event": kind, **data})

    if power_cycle_first:
        from cflib.utils.power_switch import PowerSwitch
        switch = PowerSwitch(uri)
        switch.stm_power_cycle()
        switch.close()
        event("stm_power_cycle_requested")
        progress("Requested STM power cycle; waiting 8 s for boot")
        time.sleep(8)

    progress(f"Connecting to {uri}")
    cf, session = _connect(uri, connect_timeout_s, cache)
    event("connected", phases=session.phases)
    info = _read_params(cf, INFO_PARAMS)
    decks_raw = _read_params(cf, [f"deck.{name}" for name in DECK_PARAMS])
    decks = detected_decks({k.split(".", 1)[1]: v for k, v in decks_raw.items()})
    progress(f"Connected in {session.phases.get('fully_connected')} s; decks: {decks or 'none'}")

    from cflib.crazyflie.log import LogConfig
    samples: dict[str, list[dict]] = {"health": [], "attitude": []}
    lock = threading.Lock()
    link = {"latency_p95_ms": [], "link_quality": []}
    blocks = []
    for name, variables in (("health", HEALTH_VARS), ("attitude", ATTITUDE_VARS)):
        config = LogConfig(name=name, period_in_ms=period_ms)
        for variable in variables:
            config.add_variable(variable)

        def received(timestamp, data, block, name=name):
            with lock:
                clean = {k: (v if not isinstance(v, float) or math.isfinite(v) else None)
                         for k, v in data.items()}
                samples[name].append({"fw_ms": int(timestamp), "host_ns": time.monotonic_ns(), **clean})

        config.data_received_cb.add_callback(received)
        config.error_cb.add_callback(lambda block, msg: event("log_error", block=block.name, message=msg))
        cf.log.add_config(config)
        blocks.append(config)
    cf.link_statistics.latency_updated.add_callback(
        lambda v: link["latency_p95_ms"].append((time.monotonic_ns(), float(v))))
    cf.link_statistics.link_quality_updated.add_callback(
        lambda v: link["link_quality"].append((time.monotonic_ns(), float(v))))
    console_before = len(session.console)
    for config in blocks:
        config.start()
    progress(f"Logging for {duration_s:.0f} s (read-only; no commands sent)")
    deadline = time.monotonic() + duration_s
    next_report = time.monotonic() + 10
    while (remaining := deadline - time.monotonic()) > 0:
        time.sleep(min(1.0, remaining))
        if time.monotonic() >= next_report:
            with lock:
                last = samples["health"][-1] if samples["health"] else {}
            progress(f"  {duration_s - max(0.0, deadline - time.monotonic()):5.0f} s "
                     f"vbat={last.get('pm.vbat', float('nan')):.2f} V "
                     f"samples={len(samples['health'])} lost={len(session.lost)}")
            next_report += 10
    for config in blocks:
        config.stop()
    run_console = "".join(session.console[console_before:])
    console_text = "".join(session.console)
    cf.close_link()
    event("closed")

    reconnect_results = []
    for attempt in range(reconnects):
        time.sleep(1.0)
        progress(f"Reconnect {attempt + 1}/{reconnects}")
        t = time.monotonic()
        try:
            again, s2 = _connect(uri, connect_timeout_s, cache)
            same_fw = _read_params(again, INFO_PARAMS[:3]) == {k: info[k] for k in INFO_PARAMS[:3]}
            decks_again = detected_decks({name: again.param.get_value(f"deck.{name}") for name in DECK_PARAMS})
            again.close_link()
            reconnect_results.append({"ok": same_fw and decks_again == decks,
                                      "connect_s": round(time.monotonic() - t, 3),
                                      "same_firmware": same_fw, "decks": decks_again,
                                      "phases": s2.phases})
        except ConnectionStalled as exc:
            reconnect_results.append({"ok": False, "connect_s": None, "error": str(exc)})
        event("reconnect", result=reconnect_results[-1])

    telemetry = {name: analyze_telemetry(rows, period_s=period_ms / 1e3) for name, rows in samples.items()}
    worst = max(telemetry.values(), key=lambda t: (t["resets"], len(t["gaps"]), -t["duration_s"]))
    banners = run_console.count(BOOT_BANNER)
    acceptance = evaluate_a04(duration_target_s=A04_MIN_DURATION_S, telemetry=worst,
                              connection_lost=len(session.lost), boot_banners_during_run=banners,
                              reconnects=reconnect_results, reconnects_required=reconnects,
                              decks=decks, expected_decks=expected_decks)
    latencies = [v for _, v in link["latency_p95_ms"]]
    qualities = [v for _, v in link["link_quality"]]
    summary = {
        "schema_version": 1, "job": "A04", "uri": uri, "started_unix_s": started_wall,
        "read_only": True, "power_cycle_first": power_cycle_first,
        "duration_target_s": duration_s, "period_ms": period_ms,
        "connection_phases_s": session.phases, "connection_lost": session.lost,
        "firmware": info, "deck_params": decks_raw, "decks_detected": decks,
        "expected_decks": expected_decks, "telemetry": telemetry,
        "battery": {"vbat_v": series_stats(samples["health"], "pm.vbat"),
                    "level_pct": series_stats(samples["health"], "pm.batteryLevel"),
                    "pm_state": sorted({s["pm.state"] for s in samples["health"]})},
        "flags": {name: sorted({s[name] for s in samples["health"]})
                  for name in ("sys.canfly", "sys.isFlying", "sys.isTumbled",
                               "supervisor.info", "radio.isConnected")},
        "radio_rssi": series_stats(samples["health"], "radio.rssi"),
        "attitude_deg": {k: series_stats(samples["attitude"], f"stateEstimate.{k}")
                         for k in ("roll", "pitch", "yaw")},
        "link": {"latency_p95_ms_last": latencies[-1] if latencies else None,
                 "latency_p95_ms_max": max(latencies) if latencies else None,
                 "link_quality_min": min(qualities) if qualities else None,
                 "link_quality_mean": sum(qualities) / len(qualities) if qualities else None},
        "deck_console_lines": [line for line in console_text.splitlines() if "DECK" in line],
        "boot_banners_during_run": banners, "reconnects": reconnect_results,
        "acceptance": acceptance,
        "versions": {p: version(p) for p in ("elec555-drone", "cflib")},
    }
    with (output / "telemetry.jsonl").open("w") as stream:
        for name, rows in samples.items():
            for row in rows:
                stream.write(dumps({"block": name, **row}) + "\n")
    with (output / "events.jsonl").open("w") as stream:
        for row in events:
            stream.write(dumps(row) + "\n")
    (output / "console.txt").write_text(console_text)
    write_json(output / "summary.json", summary)
    incomplete.unlink()
    return summary
