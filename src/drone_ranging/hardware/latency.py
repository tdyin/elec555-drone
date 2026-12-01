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
<style>html,body{{margin:0;height:100%;background:#fff;overflow:hidden}}canvas{{display:block;margin:auto}}</style>
</head><body><canvas id="c"></canvas><script>
const CELLS={json.dumps(cells)}, P={period_ms}, N={cycle};
const c=document.getElementById('c'), g=c.getContext('2d'); let last=-1;
function size(){{const s=Math.min(innerWidth,innerHeight)*0.9; c.width=c.height=s; c.style.marginTop=((innerHeight-s)/2)+'px'; last=-1;}}
addEventListener('resize',size); size();
function draw(){{const id=Math.floor(Date.now()/P)%N;
 if(id!==last){{last=id; const s=c.width, u=s/10; g.fillStyle='#fff'; g.fillRect(0,0,s,s); g.fillStyle='#000';
  const m=CELLS[id]; for(let r=0;r<8;r++)for(let k=0;k<8;k++) if(m[r][k]) g.fillRect(Math.floor(u*(k+1)),Math.floor(u*(r+1)),Math.ceil(u),Math.ceil(u));}}
 requestAnimationFrame(draw);}}
requestAnimationFrame(draw);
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


def measure(stream, output: Path, *, duration_s: float, start_delay_s: float, http_port: int = 8001,
            period_ms: int = PERIOD_MS, open_browser: bool = True, progress=print) -> dict:
    from pupil_apriltags import Detector
    output.mkdir(parents=True, exist_ok=False)
    body = page(period_ms)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            try:
                if self.path != "/":
                    self.send_response(404)
                    self.end_headers()
                    return
                self.send_response(200)
                self.send_header("Content-Type", "text/html")
                self.end_headers()
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass  # browser reloaded/closed the page (e.g. F11); harmless

    server = ThreadingHTTPServer(("127.0.0.1", http_port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    url = f"http://127.0.0.1:{http_port}/"
    progress(f"Latency target at {url}: make it full screen (F11) and point the drone camera at it")
    if open_browser:
        import webbrowser
        webbrowser.open(url)
    time.sleep(start_delay_s)
    detector = Detector(families="tag36h11", nthreads=2)
    wall_minus_mono_ns = time.time_ns() - time.monotonic_ns()
    rows, bounds = [], []
    started = time.monotonic()
    end_reason = "complete"
    progress(f"Measuring for {duration_s:g} s")
    try:
        for frame in stream.frames():
            receive_wall_ms = (frame.metadata.receive_timestamp_ns + wall_minus_mono_ns) / 1e6
            found = [d for d in detector.detect(frame.image) if d.hamming == 0 and d.tag_id < CYCLE]
            row = {"frame_id": frame.metadata.frame_id, "receive_wall_ms": receive_wall_ms,
                   "ids": [int(d.tag_id) for d in found]}
            if len(found) == 1:
                row["bound_ms"] = delay_upper_bound_ms(receive_wall_ms, int(found[0].tag_id), period_ms)
                bounds.append(row["bound_ms"])
            rows.append(row)
            if len(rows) % 20 == 0:
                progress(f"  {len(rows)} frames, {len(bounds)} decoded")
            if time.monotonic() - started >= duration_s:
                break
    except KeyboardInterrupt:
        end_reason = "interrupted"
    except Exception as exc:  # noqa: BLE001 - keep what was measured (e.g. stream freeze)
        end_reason = f"{type(exc).__name__}: {exc}"
        progress(f"stream ended early: {end_reason}")
    finally:
        stream.close()
        server.shutdown()
    summary = {**summarize(bounds, len(rows)), "period_ms": period_ms, "end_reason": end_reason,
               "measured_s": round(time.monotonic() - started, 1)}
    with (output / "frames.jsonl").open("x") as f:
        for row in rows:
            f.write(json.dumps(row) + "\n")
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary
