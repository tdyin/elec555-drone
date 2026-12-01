"""Capture-to-receive delay bound for the AI-deck stream (plan job C02).

The laptop screen shows a tag36h11 whose ID advances every ``period_ms`` on the
system wall clock (browser ``Date.now()``). The AI-deck films the screen. A frame
showing ID ``k`` was captured no earlier than the start of the latest display window
for ``k`` before it was received, so ``receive - window_start`` is an upper bound on
capture-to-receive delay. Screen render/refresh lag only makes the bound larger
(conservative). The bound feeds ``fly --receive-delay-bound-ms``.
"""
from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import threading
import time

import numpy as np

PERIOD_MS = 50
CYCLE = 60  # IDs 0..59 -> 3 s cycle, far longer than any plausible delay


def page(period_ms: int = PERIOD_MS, cycle: int = CYCLE) -> bytes:
    from ..target import tag36h11_cells
    cells = [tag36h11_cells(i).tolist() for i in range(cycle)]
    return f"""<!doctype html><html><head><meta charset="utf-8"><title>AI-deck latency target</title>
<style>html,body{{margin:0;height:100%;background:#fff;overflow:hidden;font:16px sans-serif}}
canvas{{position:absolute;top:0;right:0}}
#side{{position:absolute;left:8px;top:8px}} #cam{{display:block;border:4px solid #c00}}
#s{{margin-top:6px;font-weight:bold;color:#c00;white-space:pre}}</style>
</head><body><div id="side"><img id="cam" src="/stream"><div id="s">waiting for camera...</div></div>
<canvas id="c"></canvas><script>
const CELLS={json.dumps(cells)}, P={period_ms}, N={cycle};
const c=document.getElementById('c'), g=c.getContext('2d'), cam=document.getElementById('cam'),
      st=document.getElementById('s'); let last=-1;
function size(){{const s=Math.min(innerHeight, innerWidth*0.62); c.width=c.height=s;
 c.style.top=((innerHeight-s)/2)+'px'; cam.style.width=Math.max(160,innerWidth-s-30)+'px'; last=-1;}}
addEventListener('resize',size); size();
function draw(){{const id=Math.floor(Date.now()/P)%N;
 if(id!==last){{last=id; const s=c.width, u=s/10; g.fillStyle='#fff'; g.fillRect(0,0,s,s); g.fillStyle='#000';
  const m=CELLS[id]; for(let r=0;r<8;r++)for(let k=0;k<8;k++) if(m[r][k]) g.fillRect(Math.floor(u*(k+1)),Math.floor(u*(r+1)),Math.ceil(u),Math.ceil(u));}}
 requestAnimationFrame(draw);}}
requestAnimationFrame(draw);
setInterval(async()=>{{try{{const r=await (await fetch('/status')).json();
 const ok=r.recent_decode_rate>=0.3; const col=ok?'#080':'#c00';
 st.style.color=col; cam.style.borderColor=col;
 st.textContent=(r.phase==='aim'?'AIMING - measuring starts in '+r.remaining_s+' s':
   r.phase==='measure'?'MEASURING - '+r.remaining_s+' s left (hold still)':'DONE - see terminal')+
   '\\nreading tag: '+Math.round(100*r.recent_decode_rate)+'% of recent frames'+
   '\\nframes '+r.frames+'  decoded '+r.decoded+(r.last_bound_ms!=null?'  last bound '+Math.round(r.last_bound_ms)+' ms':'')+
   (r.end_reason?'\\n'+r.end_reason:'');}}catch(e){{}}}},300);
</script></body></html>""".encode()


def delay_upper_bound_ms(receive_wall_ms: float, tag_id: int, period_ms: int = PERIOD_MS,
                         cycle: int = CYCLE) -> float:
    """Receive time minus the start of the latest display window of ``tag_id`` before it."""
    slot = math.floor(receive_wall_ms / period_ms)
    slot -= (slot - tag_id) % cycle
    return receive_wall_ms - slot * period_ms


def summarize(bounds_ms: list[float], frames: int) -> dict:
    if not bounds_ms:
        return {"frames": frames, "decoded": 0}
    b = np.asarray(bounds_ms)
    return {"frames": frames, "decoded": len(b),
            "bound_ms": {"min": float(b.min()), "median": float(np.median(b)),
                         "p95": float(np.percentile(b, 95)), "p99": float(np.percentile(b, 99)),
                         "max": float(b.max())},
            "suggested_receive_delay_bound_ms": float(math.ceil(b.max() / 10) * 10 + 20),
            "note": "Upper bounds; include screen render/refresh lag and up to one display period."}


def _preview_jpeg(image: np.ndarray, detections) -> bytes | None:
    import cv2
    out = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    for d in detections:  # grey out the tag so the camera cannot decode its own preview
        cv2.fillConvexPoly(out, np.rint(d.corners).astype(np.int32), (0, 160, 0))
    ok, jpeg = cv2.imencode(".jpg", cv2.resize(out, None, fx=2, fy=2), [cv2.IMWRITE_JPEG_QUALITY, 70])
    return jpeg.tobytes() if ok else None


def measure(stream, output: Path, *, duration_s: float, start_delay_s: float, http_port: int = 8001,
            period_ms: int = PERIOD_MS, open_browser: bool = True, progress=print) -> dict:
    from collections import deque
    from pupil_apriltags import Detector
    output.mkdir(parents=True, exist_ok=False)
    body = page(period_ms)
    status = {"phase": "aim", "remaining_s": int(start_delay_s), "frames": 0, "decoded": 0,
              "recent_decode_rate": 0.0, "last_bound_ms": None, "end_reason": None}
    latest = {"jpeg": None}
    cond = threading.Condition()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, kind: str, data: bytes) -> None:
            self.send_response(200)
            self.send_header("Content-Type", kind)
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            try:
                if self.path == "/":
                    self._send("text/html", body)
                elif self.path == "/status":
                    self._send("application/json", json.dumps(status).encode())
                elif self.path == "/stream":
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
                    self.end_headers()
                    last = None
                    while status["phase"] != "done":
                        with cond:
                            cond.wait_for(lambda: latest["jpeg"] is not last, 1.0)
                            jpeg = latest["jpeg"]
                        if jpeg is None or jpeg is last:
                            continue
                        last = jpeg
                        self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
                else:
                    self.send_response(404)
                    self.end_headers()
            except (BrokenPipeError, ConnectionResetError):
                pass  # browser reloaded/closed the page (e.g. F11); harmless

    server = ThreadingHTTPServer(("127.0.0.1", http_port), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    url = f"http://127.0.0.1:{http_port}/"
    progress(f"Latency target at {url}: press F11, aim until the left panel turns green; "
             f"measuring starts after {start_delay_s:g} s")
    if open_browser:
        from ..browser import open_detached
        open_detached(url)
    detector = Detector(families="tag36h11", nthreads=2)
    wall_minus_mono_ns = time.time_ns() - time.monotonic_ns()
    rows, bounds, recent = [], [], deque(maxlen=20)
    t0 = time.monotonic()
    started = None
    end_reason = "complete"
    try:
        for frame in stream.frames():
            now = time.monotonic()
            receive_wall_ms = (frame.metadata.receive_timestamp_ns + wall_minus_mono_ns) / 1e6
            found = [d for d in detector.detect(frame.image) if d.hamming == 0 and d.tag_id < CYCLE]
            bound = (delay_upper_bound_ms(receive_wall_ms, int(found[0].tag_id), period_ms)
                     if len(found) == 1 else None)
            recent.append(bound is not None)
            if started is None and now - t0 >= start_delay_s:
                started = now
                status["phase"] = "measure"
                progress(f"Measuring for {duration_s:g} s")
            if started is not None:
                row = {"frame_id": frame.metadata.frame_id, "receive_wall_ms": receive_wall_ms,
                       "ids": [int(d.tag_id) for d in found]}
                if bound is not None:
                    row["bound_ms"] = bound
                    bounds.append(bound)
                rows.append(row)
                if len(rows) % 20 == 0:
                    progress(f"  {len(rows)} frames, {len(bounds)} decoded")
            status.update(frames=len(rows), decoded=len(bounds), last_bound_ms=bound,
                          recent_decode_rate=sum(recent) / len(recent),
                          remaining_s=int(max(0, (start_delay_s - (now - t0)) if started is None
                                              else duration_s - (now - started))))
            jpeg = _preview_jpeg(frame.image, found)
            with cond:
                latest["jpeg"] = jpeg
                cond.notify_all()
            if started is not None and now - started >= duration_s:
                break
    except KeyboardInterrupt:
        end_reason = "interrupted"
    except Exception as exc:  # noqa: BLE001 - keep what was measured (e.g. stream freeze)
        end_reason = f"{type(exc).__name__}: {exc}"
        progress(f"stream ended early: {end_reason}")
    finally:
        status.update(phase="done", end_reason=end_reason)
        stream.close()
        with cond:
            cond.notify_all()
        time.sleep(0.5)  # let the page show the final status
        server.shutdown()
    summary = {**summarize(bounds, len(rows)), "period_ms": period_ms, "end_reason": end_reason,
               "measured_s": round(time.monotonic() - started, 1) if started else 0.0}
    with (output / "frames.jsonl").open("x") as f:
        for row in rows:
            f.write(json.dumps(row) + "\n")
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary
