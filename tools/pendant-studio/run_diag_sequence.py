"""
Intellar Robotics — Standardized A/B Diagnostic Movement Sequence (T1..T5 + J1 Isolation).

Talks to the running PC Studio server (http://127.0.0.1:5000), executes the full
test sequence safely on the MechArm 270 M5, records live joint angles, servo loads,
bus voltage, temperatures, and benchmark curves, and saves a single JSON report in
docs/diagnostics/diag_run_latest.json.

Usage:
    python run_diag_sequence.py
"""

from __future__ import annotations
import json
import os
import time
import urllib.request

BASE_URL = "http://127.0.0.1:5000"
OUT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "docs", "diagnostics"))

HOME        = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
PICK_READY  = [35.0, 22.0, -28.0, 0.0, 32.0, 0.0]
PLACE_READY = [-40.0, 18.0, -20.0, 15.0, 25.0, -30.0]


def api(path: str, payload: dict | None = None) -> dict:
    data = None if payload is None else json.dumps(payload).encode("utf-8")
    req = urllib.request.Request(
        f"{BASE_URL}{path}",
        data=data,
        headers={"Content-Type": "application/json"} if data else {},
        method="POST" if data is not None else "GET",
    )
    with urllib.request.urlopen(req, timeout=8) as resp:
        return json.loads(resp.read().decode("utf-8"))


def sample_telemetry(duration_s: float, period_s: float = 0.04) -> list[dict]:
    samples = []
    t0 = time.perf_counter()
    next_t = t0
    while True:
        now = time.perf_counter()
        if now - t0 >= duration_s:
            break
        st = api("/api/state")
        samples.append({
            "t": round(now - t0, 4),
            "cmd": st["joints"],
            "real": st.get("real_joints", st["joints"]),
            "loads": st.get("loads", [0] * 6),
            "temps": st.get("temps", [0] * 6),
            "volt_mv": st.get("volt_mv", 0),
        })
        next_t += period_s
        sleep_s = next_t - time.perf_counter()
        if sleep_s > 0:
            time.sleep(sleep_s)
    return samples


def move_and_wait(name: str, joints: list[float], duration_s: float = 1.4, settle_s: float = 0.4) -> dict:
    print(f"  -> Move {name} ({duration_s:.1f}s)...")
    api("/api/move_joints", {"joints": joints, "duration_s": duration_s})
    trace = sample_telemetry(duration_s + settle_s, period_s=0.04)
    volts = [s["volt_mv"] for s in trace if s["volt_mv"] > 0]
    max_loads = [max(abs(s["loads"][i]) for s in trace) for i in range(6)]
    summary = {
        "name": name,
        "target": joints,
        "duration_s": duration_s,
        "v_min_mv": min(volts) if volts else 0,
        "v_max_mv": max(volts) if volts else 0,
        "max_abs_loads": max_loads,
        "samples": trace,
    }
    print(f"     V=[{summary['v_min_mv']/1000:.2f}..{summary['v_max_mv']/1000:.2f}V] max_loads={max_loads}")
    return summary


def run_bench(label: str, bench_type: str, duration_s: float = 6.0) -> dict:
    print(f"  -> Bench {label} ({bench_type}, {duration_s:.0f}s)...")
    api("/api/benchmark/start", {"type": bench_type, "duration_s": duration_s})
    telem_trace = sample_telemetry(duration_s + 0.8, period_s=0.05)
    data = api("/api/benchmark/data")
    volts = [s["volt_mv"] for s in telem_trace if s["volt_mv"] > 0]
    max_loads = [max(abs(s["loads"][i]) for s in telem_trace) for i in range(6)]
    m = data["metrics"]
    print(f"     hz={m['hz']} rms={m['rms_err_deg']} deg jerk={m['jerk_rms']} | V_min={min(volts)/1000 if volts else 0:.2f}V max_loads={max_loads}")
    return {
        "label": label,
        "type": bench_type,
        "metrics": m,
        "v_min_mv": min(volts) if volts else 0,
        "max_abs_loads": max_loads,
        "samples": data["samples"],
        "telem_trace": telem_trace,
    }


def run_j1_stiction_steps(base_pose: list[float]) -> dict:
    """Measure exact CW/CCW static friction breakaway threshold on J1 alone at Place Ready."""
    print("  -> T3-step: J1 stiction threshold test (Place Ready)...")
    offsets = [0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 0.0, -0.5, -1.0, -1.5, -2.0, -2.5, -3.0, 0.0]
    results = []
    for off in offsets:
        target = list(base_pose)
        target[0] = base_pose[0] + off
        api("/api/move_joints", {"joints": target, "duration_s": 0.12})
        time.sleep(0.35)
        st = api("/api/state")
        real_j1 = st.get("real_joints", st["joints"])[0]
        results.append({
            "cmd_j1": round(target[0], 2),
            "offset": off,
            "real_j1": round(real_j1, 2),
            "err_j1": round(target[0] - real_j1, 2),
            "load_j1": st.get("loads", [0] * 6)[0],
            "volt_mv": st.get("volt_mv", 0),
        })
    print("     Done T3-step.")
    return {"base_pose": base_pose, "steps": results}


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    st = api("/api/state")
    print(f"Connected mode={st['mode']} port={st['port']} estop={st['estop']} joints={st['joints']}")
    if st["estop"]:
        print("ABORT: ESTOP is active! Disarm ESTOP first.")
        return

    report = {
        "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
        "mode": st["mode"],
        "port": st["port"],
        "phases": {},
    }

    print("\n=== Phase T1: Native Atom Quintic P2P (Home -> Pick -> Place -> Home) ===")
    report["phases"]["T1_p2p"] = [
        move_and_wait("Home", HOME, 1.3),
        move_and_wait("Pick Ready", PICK_READY, 1.3),
        move_and_wait("Place Ready", PLACE_READY, 1.4),
        move_and_wait("Home", HOME, 1.4),
    ]

    print("\n=== Phase T2: Baseline Sine at Home ===")
    report["phases"]["T2_sine_home"] = run_bench("Sine Home", "sine", 6.0)

    print("\n=== Phase T3: Critical Sine + J1 Stiction Steps at Place Ready ===")
    move_and_wait("Place Ready", PLACE_READY, 1.4)
    report["phases"]["T3_sine_place"] = run_bench("Sine Place Ready", "sine", 6.0)
    report["phases"]["T3_step_j1"] = run_j1_stiction_steps(PLACE_READY)

    print("\n=== Phase T5: Circle XYZ at Place Ready ===")
    move_and_wait("Place Ready", PLACE_READY, 1.0)
    report["phases"]["T5_circle_place"] = run_bench("Circle Place Ready", "circle", 6.0)

    print("\n=== Phase T4: Symmetry Sine at Pick Ready ===")
    move_and_wait("Pick Ready", PICK_READY, 1.4)
    report["phases"]["T4_sine_pick"] = run_bench("Sine Pick Ready", "sine", 6.0)

    print("\n=== Return Home ===")
    move_and_wait("Home", HOME, 1.4)

    out_path = os.path.join(OUT_DIR, "diag_run_latest.json")
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2)
    print(f"\nSaved full diagnostic run to: {out_path}")


if __name__ == "__main__":
    main()
