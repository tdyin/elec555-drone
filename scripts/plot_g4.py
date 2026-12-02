"""Plots for the G4 results summary (reports/g4/). Needs matplotlib, which is not a project
dependency: run with any Python that has it, e.g. `python scripts/plot_g4.py`."""
from pathlib import Path
import json
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
FLIGHT = ROOT / "data" / "flight"
OUT = ROOT / "reports" / "g4"
SETPOINT, TOL = 0.75, 0.10


def rows(name):
    with open(FLIGHT / name / "flight.jsonl") as f:
        return [json.loads(line) for line in f if line.strip()]


def track_trace(name):
    rs = rows(name)
    t0 = next(r["time_s"] for r in rs if r["state"] == "TRACK")
    pts, cmd = [], []
    for r in rs:
        t = r["time_s"] - t0
        if r["state"] in ("HOLD", "TRACK", "LAND") and r.get("measurement_valid") and r.get("depth_m"):
            pts.append((t, r["depth_m"], r["state"]))
        if r["state"] == "TRACK":
            cmd.append((t, r.get("bounded_mps") or 0.0))
    t_end = max(t for t, _ in cmd)
    return pts, cmd, t_end


def depth_plot():
    runs = [("g4-03", "g4-03  PASS  (kp 0.5)"),
            ("g4-05", "g4-05  start 0.849 m (1 mm outside start check)"),
            ("g4-06", "g4-06  settled 1.6 s, landed by operator at 18.7 s")]
    fig, axes = plt.subplots(len(runs), 1, figsize=(10, 8.5), sharex=True)
    for ax, (name, title) in zip(axes, runs):
        pts, _, t_end = track_trace(name)
        ax.axhspan(SETPOINT - TOL, SETPOINT + TOL, color="tab:green", alpha=0.12, label="±0.10 m")
        ax.axhline(SETPOINT, color="tab:green", lw=1, label="setpoint 0.75 m")
        ax.axvline(0, color="k", lw=1, ls="--", label="tracking enabled (e)")
        ax.axvline(10, color="tab:orange", lw=1, ls=":", label="10 s settle limit")
        ax.axvline(t_end, color="tab:red", lw=1, ls="--", label="tracking ended")
        for state, c in (("HOLD", "0.6"), ("TRACK", "tab:blue"), ("LAND", "tab:red")):
            sel = [(t, z) for t, z, s in pts if s == state]
            if sel:
                ax.plot(*zip(*sel), ".", ms=3, color=c, label=f"camera depth ({state})")
        ax.set_title(title, fontsize=10, loc="left")
        ax.set_ylabel("depth to tag (m)")
        ax.set_ylim(0.6, 1.0)
        ax.grid(alpha=0.3)
    axes[-1].set_xlabel("time since tracking enabled (s)")
    axes[-1].set_xlim(-5, 50)
    axes[0].legend(fontsize=7, ncol=4, loc="upper right")
    fig.suptitle("G4: camera-measured distance, start ~0.9 m, command 0.75 m", fontsize=12)
    fig.tight_layout()
    fig.savefig(OUT / "g4-depth.png", dpi=150)


def hover_plot():
    fig, ax = plt.subplots(figsize=(8, 4))
    for name, label in (("g2-hover-01", "velocity hold (g2-hover-01)"),
                        ("g2-hover-02", "position hold (g2-hover-02)")):
        all_rows = rows(name)
        ready = [r for r in all_rows if r["state"] == "READY" and r.get("telemetry")][-1]
        rs = [r for r in all_rows if r["state"] in ("TAKEOFF", "HOLD") and r.get("telemetry")]
        t0 = rs[0]["time_s"]
        x0, y0 = ready["telemetry"]["x_m"], ready["telemetry"]["y_m"]  # arming point
        t = [r["time_s"] - t0 for r in rs]
        ax.plot(t, [r["telemetry"]["x_m"] - x0 for r in rs], label=f"{label}: x")
        ax.plot(t, [r["telemetry"]["y_m"] - y0 for r in rs], ls="--", label=f"{label}: y")
    ax.set_xlabel("time since lift-off command (s)")
    ax.set_ylabel("Flow-deck position from arming point (m)")
    ax.set_title("Hover drift before and after position-hold setpoints", fontsize=11)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT / "hover-drift.png", dpi=150)


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    depth_plot()
    hover_plot()
    print("wrote", *sorted(p.name for p in OUT.glob("*.png")), file=sys.stderr)
