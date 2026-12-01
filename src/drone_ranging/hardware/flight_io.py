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
from typing import Callable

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
        # Link errors during connection setup arrive as connection_failed; treat them the same.
        self.cf.connection_failed.add_callback(self._on_lost)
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
        # cflib clears cf.link before running its disconnect callbacks, and those callbacks
        # can abort early (cflib 0.1.34: a link error raised in the ping thread makes
        # link_statistics.stop() join itself -> RuntimeError, so our callbacks never run;
        # seen in f06-vis-02). Check the link object directly as well.
        if self.cf.link is None:
            if not self._lost.is_set():
                self.lost_messages.append("cf.link is None (link error; callbacks may not have run)")
                self._lost.set()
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
        if setpoint.kind == "position":
            commander.send_position_setpoint(setpoint.x, setpoint.y, setpoint.z, 0.0)
        else:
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
        self.latest_frame = None  # newest received frame, for the optional view only
        self._thread = threading.Thread(target=self._receive, name="camera-receiver", daemon=True)

    def start(self) -> None:
        self.worker.start()
        self._thread.start()

    def _receive(self) -> None:
        try:
            for frame in self.stream.frames():
                self.latest_frame = frame
                self.slot.put(frame)
            self.end_reason = "stream_ended"
        except Exception as exc:  # noqa: BLE001 - any failure just makes results stale
            self.end_reason = f"{type(exc).__name__}: {exc}"

    def wait_first_frame(self, timeout_s: float) -> bool:
        """True once a frame has arrived; False on timeout or if the stream already ended."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self.latest_frame is not None:
                return True
            if self.end_reason is not None:
                return False
            time.sleep(0.05)
        return self.latest_frame is not None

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


STATE_COLORS = {"TRACK": (0, 200, 0), "HOLD": (0, 200, 230), "TAKEOFF": (0, 200, 230),
                "LAND": (0, 0, 230), "ABORT": (0, 0, 230)}

BROWSER_KEYS = {" ": " ", "Escape": "\x1b", "t": "t", "e": "e", "d": "d", "l": "l", "q": "q", "x": "x"}


def view_page(token: str) -> bytes:
    """Live view; keys typed here are forwarded with a per-session token (no cross-site injection).

    Frames are polled one at a time (no long-lived MJPEG connection), so stale tabs from
    earlier runs cannot exhaust the browser's per-host connection limit and block keys.
    """
    return f"""<!doctype html><html><head><meta charset="utf-8"><title>Flight view</title>
<style>body{{margin:0;background:#111;color:#ccc;font:15px sans-serif;text-align:center}}
img{{width:min(96vw,972px);margin-top:6px}} #k{{font-weight:bold}} #w{{color:#f33;font:bold 22px sans-serif}}</style></head>
<body><img id="v"><div id="w"></div><div>Keys work in this window or the terminal:
t takeoff &middot; e track &middot; d stop tracking &middot; l land &middot; q land+quit &middot;
<b>SPACE / Esc / x = ABORT</b> &nbsp; <span id="k"></span></div><script>
const T={token!r}, K={list(BROWSER_KEYS)!r};
const out=document.getElementById('k'), img=document.getElementById('v'), warn=document.getElementById('w');
let lastOk=Date.now(), url=null;
async function poll(){{
  try {{ const r = await fetch('/frame.jpg', {{cache:'no-store'}});
    if (r.status===200) {{ const b = await r.blob(); const u = URL.createObjectURL(b);
      img.src = u; if (url) URL.revokeObjectURL(url); url = u; lastOk = Date.now(); }}
  }} catch (e) {{}}
  warn.textContent = (Date.now()-lastOk > 1500) ? 'VIEW DISCONNECTED - flight program stopped? Use the terminal.' : '';
  setTimeout(poll, 140);
}}
poll();
addEventListener('keydown', ev => {{ const k = ev.key.length===1 ? ev.key.toLowerCase() : ev.key;
  if (!K.includes(k)) return; ev.preventDefault();
  const name = k===' ' ? 'SPACE' : k;
  fetch('/key', {{method:'POST', headers:{{'X-Token':T}}, body:k}})
    .then(r => {{ out.style.color = r.ok ? '#ff0' : '#f33';
                  out.textContent = r.ok ? 'sent: ' + name : 'KEY NOT SENT (' + r.status + ') - use the terminal'; }})
    .catch(() => {{ out.style.color = '#f33'; out.textContent = 'KEY NOT SENT - use the terminal'; }}); }});
</script></body></html>""".encode()


class FlightView:
    """Browser view of the camera, tag overlay, and flight status. Its only input path is
    forwarding operator keys (same set as the terminal) to ``key_sink``."""

    def __init__(self, camera: CameraFeed, port: int = 0, period_s: float = 0.15):
        import secrets
        self.camera, self.port, self.period_s = camera, port, period_s
        self.token = secrets.token_urlsafe(16)
        self.key_sink: Callable[[str], None] | None = None
        self.status: dict = {}
        self._jpeg = None
        self._cond = threading.Condition()
        self._stop = threading.Event()
        self._server = None

    def update(self, record: dict) -> None:
        reason = str(record.get("reason", ""))
        if reason.startswith(("arm_refused", "enable_refused", "fault:")):
            self._sticky = (time.monotonic() + 3.0, reason)
        sticky = getattr(self, "_sticky", None)
        if sticky and time.monotonic() < sticky[0] and not reason.startswith(("arm_refused", "enable_refused",
                                                                               "fault:")):
            record = {**record, "reason": sticky[1]}
        self.status = record  # whole-dict replacement; the render thread only reads it

    def render(self, now_ns: int | None = None):
        import cv2
        import numpy as np
        now_ns = time.monotonic_ns() if now_ns is None else now_ns
        frame = self.camera.latest_frame
        record = self.status
        vision = record.get("vision") or {}
        if frame is None:
            img = np.zeros((244 * 3, 324 * 3, 3), np.uint8)
        else:
            img = cv2.cvtColor(frame.image, cv2.COLOR_GRAY2BGR)
            result = self.camera.worker.latest()
            if result is not None and result.estimate.corners_px is not None \
                    and frame.metadata.frame_id - result.metadata.frame_id <= 3:
                color = (0, 200, 0) if vision.get("state") == "valid" else (0, 0, 230)
                cv2.polylines(img, [np.rint(result.estimate.corners_px).astype(np.int32)], True, color, 2)
            img = cv2.resize(img, None, fx=3, fy=3, interpolation=cv2.INTER_NEAREST)
        state = record.get("state", "--")
        cv2.putText(img, state, (12, 48), cv2.FONT_HERSHEY_SIMPLEX, 1.6,
                    STATE_COLORS.get(state, (220, 220, 220)), 4)
        depth, age = vision.get("depth_m"), vision.get("age_ms")
        v = record.get("bounded_mps")
        telemetry = record.get("telemetry") or {}
        lines = [f"{record.get('reason', '')}",
                 f"vision: {vision.get('state', '--')} ({vision.get('reason', '')})",
                 f"Z = {depth:.3f} m" if depth is not None else "Z = --",
                 f"age = {age:.0f} ms" if age is not None else "age = --",
                 f"v cmd = {v:+.3f} m/s (+ = toward tag)" if v is not None else "v cmd = --",
                 (f"height {telemetry['z_m']:.2f} m" if telemetry.get("z_m") is not None else "")
                 + (f"   battery {telemetry['vbat_v']:.2f} V" if telemetry.get("vbat_v") else "")]
        for i, line in enumerate(lines):
            cv2.putText(img, line, (12, 90 + 32 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 0), 2)
        reason = str(record.get("reason", ""))
        banner = None
        if reason.startswith("arm_refused"):
            banner = "ARM REFUSED: " + reason.split(":", 1)[1]
        elif reason.startswith("enable_refused"):
            banner = "TRACKING REFUSED: wait for steady green tag, press e again"
        elif reason.startswith("fault:"):
            banner = "LANDING: " + reason.split(":", 1)[1]
        if banner:
            cv2.putText(img, banner, (12, img.shape[0] // 2), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 3)
        if frame is None:
            cv2.putText(img, "WAITING FOR CAMERA", (12, img.shape[0] - 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 230), 3)
        else:
            idle_s = (now_ns - frame.metadata.receive_timestamp_ns) / 1e9
            if idle_s > 1.0:
                cv2.putText(img, f"NO NEW FRAMES for {idle_s:.1f} s", (12, img.shape[0] - 20),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 230), 3)
        ok, jpeg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])
        return jpeg.tobytes() if ok else None

    def _loop(self) -> None:
        while not self._stop.wait(self.period_s):
            try:
                jpeg = self.render()
            except Exception:  # noqa: BLE001 - the view must never disturb the flight
                continue
            with self._cond:
                self._jpeg = jpeg
                self._cond.notify_all()

    def start(self) -> str:
        from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
        view = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_POST(self):
                if self.path != "/key" or self.headers.get("X-Token") != view.token:
                    self.send_response(403)
                    self.end_headers()
                    return
                length = min(int(self.headers.get("Content-Length") or 0), 16)
                key = BROWSER_KEYS.get(self.rfile.read(length).decode(errors="ignore"))
                if key is None or view.key_sink is None:
                    self.send_response(409)
                    self.end_headers()
                    return
                view.key_sink(key)
                self.send_response(204)
                self.end_headers()

            def do_GET(self):
                try:
                    if self.path == "/frame.jpg":
                        jpeg = view._jpeg
                        if jpeg is None:
                            self.send_response(204)
                            self.end_headers()
                            return
                        self.send_response(200)
                        self.send_header("Content-Type", "image/jpeg")
                        self.send_header("Cache-Control", "no-store")
                        self.send_header("Content-Length", str(len(jpeg)))
                        self.end_headers()
                        self.wfile.write(jpeg)
                        return
                    if self.path not in ("/", "/index.html"):
                        self.send_response(404)
                        self.end_headers()
                        return
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html")
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(view_page(view.token))
                except (BrokenPipeError, ConnectionResetError):
                    pass

        self._server = ThreadingHTTPServer(("127.0.0.1", self.port), Handler)
        self._server.daemon_threads = True
        threading.Thread(target=self._server.serve_forever, daemon=True, name="view-http").start()
        threading.Thread(target=self._loop, daemon=True, name="view-render").start()
        self.port = self._server.server_address[1]
        return f"http://127.0.0.1:{self.port}/"

    def stop(self) -> None:
        self._stop.set()
        with self._cond:
            self._cond.notify_all()
        if self._server is not None:
            self._server.shutdown()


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

    def inject(self, char: str) -> None:
        """Key from the browser view; handled exactly like a terminal key."""
        with self._lock:
            self._keys.append(char)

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


CAMERA_CHECK_S = 5.0  # a frozen AI-deck accepts TCP but sends nothing; refuse before arming


def run_flight(*, uri: str, output: Path, limits, mount, envelope, camera_args: dict | None,
               dry_run: bool, view_port: int | None = None, confirm=input, progress=print) -> dict:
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
    camera = None
    if camera_args is not None:
        from ..acquisition.wifistreamer import WifiImageStream
        stream = WifiImageStream(camera_args["host"], camera_args["port"], timeout_s=1.0)
        camera = CameraFeed(stream, camera_args["calibration"], camera_args["config"],
                            receive_delay_bound_s=camera_args["receive_delay_bound_s"],
                            max_age_s=limits.max_age_s)
        camera.start()
        progress(f"Checking camera: waiting up to {CAMERA_CHECK_S:g} s for a first frame...")
        if not camera.wait_first_frame(CAMERA_CHECK_S):
            camera.stop()
            reason = camera.end_reason or "no frame"
            progress(f"CAMERA CHECK FAILED ({reason}). The AI-deck stream is frozen or not up yet: "
                     "power-cycle the drone, wait ~20 s for its WiFi, then rerun.")
            write_json(output / "summary.json", {"end_reason": "camera_check_failed",
                                                 "camera_end": reason})
            incomplete.unlink()
            return {"end_reason": "camera_check_failed", "camera_end": reason}
        progress("Camera OK.")
    if not dry_run:
        mode = "PROPS-OFF BENCH TEST" if envelope.bench_props_off else "FLIGHT"
        progress(f"*** {mode}: motors WILL spin. height {envelope.height_m} m, "
                 f"speed <= {limits.max_speed_mps} m/s, displacement <= {limits.max_displacement_m} m, "
                 f"fence {envelope.fence_m} m, max {envelope.max_flight_s:g} s ***")
        expected = "props off" if envelope.bench_props_off else "fly"
        if confirm(f"Spotter ready, area clear? Type '{expected}' to continue: ").strip().lower() != expected:
            if camera is not None:
                camera.stop()
            incomplete.unlink()
            return {"end_reason": "not_confirmed"}
    view = None
    if camera is not None and view_port is not None:
        view = FlightView(camera, view_port)
        url = view.start()
        from ..browser import open_detached
        open_detached(url)
        progress(f"Live view: {url}. Keys work in the view window or this terminal "
                 "(SPACE = abort in both).")
    link = None
    keys = None
    log_file = None
    try:
        link = CrazyflieLink(uri, output / "toc_cache", send_motors=not dry_run, progress=progress)
        keys = KeyReader()
        if view is not None:
            view.key_sink = keys.inject
        log_file = (output / "flight.jsonl").open("x")
        last_print = [0.0]

        def log(record: dict) -> None:
            log_file.write(dumps(record) + "\n")
            if view is not None:
                view.update(record)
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
        if view is not None:
            view.stop()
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
