"""Hardware adapters for ``control.flight.FlightSession``: radio, camera, keyboard.

Thin by design: all decisions live in the hardware-free loop. ``cflib`` is imported
lazily. Nothing here power-cycles the vehicle or restarts the camera stream: a frozen
stream only makes measurements stale, and the supervisor lands.
"""
from __future__ import annotations

import os
from pathlib import Path
import select
import sys
import termios
import threading
import time
import tty

from ..acquisition.latest import LatestFrameSlot
from ..config import Calibration, RangingConfig
from ..control.controller import Measurement
from ..control.flight import POST_STOP_STREAM_S, Setpoint, Telemetry
from ..perception.live import AgePolicy, LiveRangingWorker
from ..perception.pipeline import RangingPipeline
from .crazyflie_check import _connect

TELEMETRY_VARS = ("pm.vbat", "stateEstimate.x", "stateEstimate.y", "stateEstimate.z")


class CrazyflieLink:
    """Connection, telemetry, and the one command path (hover/stop setpoints)."""

    def __init__(self, uri: str, cache: Path, *, send_motors: bool, period_ms: int = 50,
                 connect_timeout_s: float = 20.0, progress=print):
        import cflib.crtp
        from cflib.crazyflie.log import LogConfig
        cflib.crtp.init_drivers()
        self.send_motors = send_motors
        cache.mkdir(parents=True, exist_ok=True)
        self.cf, session = _connect(uri, connect_timeout_s, cache)
        self._lock = threading.Lock()
        self._telemetry: Telemetry | None = None
        self._lost = threading.Event()
        self.lost_messages: list[str] = []
        self.cf.connection_lost.add_callback(self._on_lost)
        self.cf.disconnected.add_callback(lambda _uri: self._lost.set())
        flow = self.cf.param.get_value("deck.bcFlow2")
        if str(flow) != "1":
            self.close()
            raise RuntimeError("Flow deck v2 not detected (deck.bcFlow2 != 1); refusing to fly")
        progress("Resetting Kalman estimator")
        self.cf.param.set_value("kalman.resetEstimation", "1")
        time.sleep(0.1)
        self.cf.param.set_value("kalman.resetEstimation", "0")
        time.sleep(2.0)
        config = LogConfig(name="flight", period_in_ms=period_ms)
        for name in TELEMETRY_VARS:
            config.add_variable(name, "float")
        config.add_variable("supervisor.info", "uint16_t")
        config.add_variable("motor.m1", "uint16_t")
        config.data_received_cb.add_callback(self._on_log)
        self.cf.log.add_config(config)
        config.start()
        self._log_config = config
        self._armed = False
        self.phases = session.phases

    def _on_lost(self, _uri, message) -> None:
        self.lost_messages.append(str(message))
        self._lost.set()

    def _on_log(self, _timestamp, data, _block) -> None:
        t = Telemetry(time.monotonic(), data.get("pm.vbat"), data.get("stateEstimate.x"),
                      data.get("stateEstimate.y"), data.get("stateEstimate.z"),
                      data.get("supervisor.info"), data.get("motor.m1"))
        with self._lock:
            self._telemetry = t

    def telemetry(self) -> Telemetry | None:
        with self._lock:
            return self._telemetry

    def link_lost(self) -> bool:
        return self._lost.is_set()

    def send(self, setpoint: Setpoint) -> None:
        if not self.send_motors:
            return
        commander = self.cf.commander
        if setpoint.kind == "stop":
            commander.send_stop_setpoint()
            return
        if not self._armed:
            # No-op on firmware that auto-arms; required where arming is manual.
            self.cf.supervisor.send_arming_request(True)
            self._armed = True
        commander.send_hover_setpoint(setpoint.vx, setpoint.vy, 0.0, setpoint.z)

    def close(self) -> None:
        try:
            if self.send_motors and not self.link_lost():
                # Stream stops past the firmware's 2 s flying hysteresis so it lands in
                # Landed rather than Locked (see control.flight.POST_STOP_STREAM_S).
                end = time.monotonic() + POST_STOP_STREAM_S
                while time.monotonic() < end:
                    self.cf.commander.send_stop_setpoint()
                    time.sleep(0.1)
                if self._armed:
                    self.cf.supervisor.send_arming_request(False)
        except Exception:  # noqa: BLE001 - best effort on a dying link
            pass
        self.cf.close_link()


class CameraFeed:
    """Receiver thread -> latest-frame slot -> ranging worker. Never reconnects."""

    def __init__(self, stream, calibration_path: Path, config_path: Path, *,
                 receive_delay_bound_s: float, max_age_s: float):
        pipeline = RangingPipeline(Calibration.load(calibration_path), RangingConfig.load(config_path))
        self.policy = AgePolicy(max_age_ns=round(max_age_s * 1e9),
                                receive_delay_bound_ns=round(receive_delay_bound_s * 1e9))
        self.stream = stream
        self.slot = LatestFrameSlot()
        self.worker = LiveRangingWorker(self.slot, pipeline.estimate, self.policy)
        self.end_reason: str | None = None
        self._thread = threading.Thread(target=self._receive, name="camera-receiver", daemon=True)

    def start(self) -> None:
        self.worker.start()
        self._thread.start()

    def _receive(self) -> None:
        try:
            for frame in self.stream.frames():
                self.slot.put(frame)
            self.end_reason = "stream_ended"
        except Exception as exc:  # noqa: BLE001 - any failure just makes results stale
            self.end_reason = f"{type(exc).__name__}: {exc}"

    def measurement(self) -> tuple[Measurement, dict]:
        status = self.worker.status()
        vision = {"state": status.state, "reason": status.reason, "frame_id": status.frame_id,
                  "age_ms": None if status.age_ns is None else status.age_ns / 1e6,
                  "depth_m": status.depth_m, "translation_m": status.translation_m,
                  "stream_end": self.end_reason, "received": self.slot.received}
        age = None if status.age_ns is None else status.age_ns / 1e9
        if status.state == "valid":
            return Measurement(status.frame_id, True, status.depth_m, status.translation_m[0], age), vision
        return Measurement(status.frame_id, False, age_s=age), vision

    def stop(self) -> None:
        self.worker.stop()
        self.stream.close()


class KeyReader:
    """Single-key input from the terminal in cbreak mode (Ctrl-C still raises)."""

    def __init__(self, stream=sys.stdin):
        if not stream.isatty():
            raise RuntimeError("Flight needs an interactive terminal for the abort key")
        self.fd = stream.fileno()
        self._saved = termios.tcgetattr(self.fd)
        self._keys: list[str] = []
        self._lock = threading.Lock()
        self._stop = threading.Event()
        tty.setcbreak(self.fd)
        self._thread = threading.Thread(target=self._read, name="keys", daemon=True)
        self._thread.start()

    def _read(self) -> None:
        while not self._stop.is_set():
            ready, _, _ = select.select([self.fd], [], [], 0.05)
            if ready:
                char = os.read(self.fd, 1).decode(errors="ignore").lower()
                with self._lock:
                    self._keys.append(char)

    def keys(self) -> list[str]:
        with self._lock:
            keys, self._keys = self._keys, []
        return keys

    def close(self) -> None:
        self._stop.set()
        self._thread.join(0.5)
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self._saved)


class LiveFlightIO:
    def __init__(self, keys: KeyReader, camera: CameraFeed | None, link: CrazyflieLink):
        self._keys, self.camera, self.link = keys, camera, link

    def keys(self):
        return self._keys.keys()

    def measurement(self):
        if self.camera is None:
            return Measurement(None, False), {"state": "disabled"}
        return self.camera.measurement()

    def telemetry(self):
        return self.link.telemetry()

    def link_lost(self):
        return self.link.link_lost()


def run_flight(*, uri: str, output: Path, limits, mount, envelope, camera_args: dict | None,
               dry_run: bool, confirm=input, progress=print) -> dict:
    """Interactive flight. ``camera_args`` None = no vision (hover-only test)."""
    from dataclasses import asdict
    from ..control.flight import HELP, FlightSession
    from ..jsonio import dumps, write_json

    output.mkdir(parents=True, exist_ok=False)
    incomplete = output / "INCOMPLETE"
    incomplete.write_text("Flight session has not finished cleanly.\n")
    header = {"uri": uri, "dry_run": dry_run, "limits": asdict(limits), "mount": asdict(mount),
              "envelope": asdict(envelope), "camera": {k: str(v) for k, v in (camera_args or {}).items()},
              "started_unix_s": time.time()}
    write_json(output / "session.json", header)
    if not dry_run:
        mode = "PROPS-OFF BENCH TEST" if envelope.bench_props_off else "FLIGHT"
        progress(f"*** {mode}: motors WILL spin. height {envelope.height_m} m, "
                 f"speed <= {limits.max_speed_mps} m/s, displacement <= {limits.max_displacement_m} m, "
                 f"fence {envelope.fence_m} m, max {envelope.max_flight_s:g} s ***")
        expected = "props off" if envelope.bench_props_off else "fly"
        if confirm(f"Spotter ready, area clear? Type '{expected}' to continue: ").strip().lower() != expected:
            incomplete.unlink()
            return {"end_reason": "not_confirmed"}
    camera = None
    if camera_args is not None:
        from ..acquisition.wifistreamer import WifiImageStream
        stream = WifiImageStream(camera_args["host"], camera_args["port"], timeout_s=1.0)
        camera = CameraFeed(stream, camera_args["calibration"], camera_args["config"],
                            receive_delay_bound_s=camera_args["receive_delay_bound_s"],
                            max_age_s=limits.max_age_s)
        camera.start()
    link = None
    keys = None
    log_file = None
    try:
        link = CrazyflieLink(uri, output / "toc_cache", send_motors=not dry_run, progress=progress)
        keys = KeyReader()
        log_file = (output / "flight.jsonl").open("x")
        last_print = [0.0]

        def log(record: dict) -> None:
            log_file.write(dumps(record) + "\n")
            now = time.monotonic()
            if now - last_print[0] >= 0.5:
                last_print[0] = now
                v, t = record["vision"], record["telemetry"] or {}
                depth = f"{v['depth_m']:.3f}" if v.get("depth_m") is not None else "--"
                age = f"{v['age_ms']:.0f}" if v.get("age_ms") is not None else "--"
                z = f"{t['z_m']:.2f}" if t.get("z_m") is not None else "--"
                vb = f"{t['vbat_v']:.2f}" if t.get("vbat_v") is not None else "--"
                vel = record["bounded_mps"] or 0.0
                m1 = t.get("motor_m1")
                info = t.get("supervisor_info")
                fw = "--" if info is None else ("LOCKED" if info & 0x40 else f"0x{info:03x}")
                progress(f"\r{record['state']:<8} vision={str(v.get('state')):<7} Z={depth} age={age}ms "
                         f"v={vel:+.3f} z={z} vbat={vb} m1={m1 if m1 is not None else '--'} fw={fw} "
                         f"{record['reason']}\r")

        progress(HELP + ("  [DRY RUN: no setpoints sent]" if dry_run else ""))
        session = FlightSession(limits, mount, envelope, LiveFlightIO(keys, camera, link), link,
                                log=log, status=lambda s: progress(f"\r>>> {s}\r"))
        result = session.run()
    finally:
        if keys is not None:
            keys.close()
        if link is not None:
            link.close()
        if camera is not None:
            camera.stop()
        if log_file is not None:
            log_file.close()
    summary = {**asdict(result), "link_lost_messages": link.lost_messages,
               "camera": None if camera is None else {"stream_end": camera.end_reason,
                                                      **camera.worker.counters()}}
    write_json(output / "summary.json", summary)
    incomplete.unlink()
    return summary
