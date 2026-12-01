"""Live AI-deck preview in a browser window (MJPEG over HTTP), with detection overlays.

Bench aid for aiming targets: shows the newest frame with checkerboard corners
(``--checkerboard``) or the AprilTag estimate (``--calibration``). With ``--record``,
checkerboard mode saves only frames where the full board was detected, so the
recording feeds ``calibrate`` directly. Display only; nothing here is control input.
"""
from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import threading
import time
from typing import Callable

import cv2
import numpy as np

from .latest import LatestFrameSlot
from .recording import RecordingWriter

PAGE = b"""<!doctype html><html><head><meta charset="utf-8"><title>AI-deck preview</title>
<style>body{margin:0;background:#111;color:#ddd;font:14px sans-serif;text-align:center}
img{width:min(96vw,972px);image-rendering:pixelated;margin-top:8px}</style></head>
<body><img src="/stream"><div>AI-deck live preview (3x). Close the tab or Ctrl-C the command to stop.</div>
</body></html>"""


class Annotator:
    """Turns a grayscale frame into (annotated BGR image, detected?)."""

    def __init__(self, checkerboard=None, pipeline=None):
        self.checkerboard, self.pipeline = checkerboard, pipeline
        self.detections = 0

    def __call__(self, image: np.ndarray) -> tuple[np.ndarray, bool, str]:
        if self.checkerboard is not None:
            from ..calibration import detect_checkerboard
            corners = detect_checkerboard(image, self.checkerboard)
            out = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
            if corners is not None:
                cv2.drawChessboardCorners(out, self.checkerboard.pattern,
                                          corners.reshape(-1, 1, 2).astype(np.float32), True)
                self.detections += 1
                return out, True, f"BOARD FOUND ({self.detections} saved)"
            return out, False, f"no board ({self.detections} saved)"
        if self.pipeline is not None:
            from ..perception.pipeline import overlay
            estimate = self.pipeline.estimate(image)
            record = {"valid": estimate.valid, "corners_px": estimate.corners_px,
                      "depth_m": estimate.depth_m, "range_m": estimate.range_m,
                      "reason": estimate.reason}
            out = overlay(image, record)
            text = (f"Z={estimate.depth_m:.3f} m  x={estimate.translation_m[0]:+.3f} m"
                    if estimate.valid else f"no valid tag ({estimate.reason})")
            return out, estimate.valid, text
        return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR), False, ""


class Preview:
    def __init__(self, client: Callable, annotate: Annotator, *, port: int = 8000,
                 record: Path | None = None, recover: Callable[[], None] | None = None,
                 max_recoveries: int = 0, progress=print):
        self.client, self.annotate, self.port = client, annotate, port
        self.recover, self.max_recoveries, self.progress = recover, max_recoveries, progress
        self.slot = LatestFrameSlot()
        self._jpeg = None
        self._jpeg_cond = threading.Condition()
        self._stop = threading.Event()
        self.writer = RecordingWriter(record, {"kind": "aideck_preview_capture",
                                               "saved": "frames with full checkerboard detection"}) \
            if record is not None else None
        self.received = self.processed = 0
        self.status = "connecting"

    def _receive(self) -> None:
        recoveries = 0
        while not self._stop.is_set():
            stream = self.client()
            try:
                self.status = "streaming"
                for frame in stream.frames():
                    self.slot.put(frame)
                    self.received += 1
                    if self._stop.is_set():
                        return
            except Exception as exc:  # noqa: BLE001 - shown on screen; maybe recovered
                self.status = f"stream stopped: {exc}"
                self.progress(self.status)
            finally:
                stream.close()
            if self._stop.is_set():
                return
            if self.recover is None or recoveries >= self.max_recoveries:
                self.status += " (no recovery; restart the command)"
                return
            recoveries += 1
            self.status = f"recovering ({recoveries}/{self.max_recoveries}): power cycling deck"
            self.progress(self.status)
            try:
                self.recover()
            except Exception as exc:  # noqa: BLE001
                self.status = f"recovery failed: {exc}"
                self.progress(self.status)
                return

    def _process(self) -> None:
        while not self._stop.is_set():
            frame = self.slot.get(0.2)
            if frame is None:
                continue
            image, detected, text = self.annotate(frame.image)
            if detected and self.writer is not None and self.annotate.checkerboard is not None:
                self.writer.append(frame.image, frame.metadata)
            self.processed += 1
            big = cv2.resize(image, None, fx=3, fy=3, interpolation=cv2.INTER_NEAREST)
            color = (0, 200, 0) if detected else (0, 0, 230)
            cv2.putText(big, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, color, 2)
            if self.status != "streaming":
                cv2.putText(big, self.status[:70], (10, big.shape[0] - 15),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 2)
            ok, jpeg = cv2.imencode(".jpg", big, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                with self._jpeg_cond:
                    self._jpeg = jpeg.tobytes()
                    self._jpeg_cond.notify_all()

    def _handler(self):
        preview = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                if self.path != "/stream":
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html")
                    self.end_headers()
                    self.wfile.write(PAGE)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                last = None
                try:
                    while not preview._stop.is_set():
                        with preview._jpeg_cond:
                            preview._jpeg_cond.wait_for(lambda: preview._jpeg is not last
                                                        or preview._stop.is_set(), 1.0)
                            jpeg = preview._jpeg
                        if jpeg is None or jpeg is last:
                            continue
                        last = jpeg
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    return
        return Handler

    def run(self, duration_s: float | None = None, open_browser: bool = True) -> dict:
        server = ThreadingHTTPServer(("127.0.0.1", self.port), self._handler())
        server.daemon_threads = True
        threads = [threading.Thread(target=self._receive, daemon=True, name="preview-rx"),
                   threading.Thread(target=self._process, daemon=True, name="preview-proc"),
                   threading.Thread(target=server.serve_forever, daemon=True, name="preview-http")]
        for thread in threads:
            thread.start()
        url = f"http://127.0.0.1:{self.port}/"
        self.progress(f"Preview at {url}  (Ctrl-C to stop)")
        if open_browser:
            import webbrowser
            webbrowser.open(url)
        started = time.monotonic()
        try:
            while duration_s is None or time.monotonic() - started < duration_s:
                time.sleep(0.5)
        except KeyboardInterrupt:
            pass
        finally:
            self._stop.set()
            self.slot.close()
            server.shutdown()
            if self.writer is not None:
                self.writer.close()
        return {"received": self.received, "processed": self.processed,
                "saved": self.annotate.detections if self.writer is not None else 0,
                "status": self.status}
