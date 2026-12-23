"""
Fast targeted T3 (Place Ready Sine) A/B tester with live 50 Hz Atom @SCOPE capture on COM10.
"""

from __future__ import annotations
import json
import sys
import threading
import time
import urllib.request
import numpy as np
import serial

BASE_URL = "http://127.0.0.1:5000"
HOME        = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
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


def send_atom_cmd(ser: serial.Serial, cmd: str) -> str:
    ser.reset_input_buffer()
    ser.write((cmd.strip() + "\n").encode("ascii"))
    time.sleep(0.15)
    raw = ser.read(1024).decode("latin1", errors="ignore")
    for ln in raw.splitlines():
        if ln.startswith("OK_") or ln.startswith("SERVO") or ln.startswith("BEGIN"):
            return ln.strip()
    return raw.strip()[:80]


def run_single_t3(ser: serial.Serial, label: str, cfg_cmd: str, pid_cmd: str | None = None) -> dict:
    if pid_cmd:
        print(f"  [{label}] {send_atom_cmd(ser, pid_cmd)}")
    print(f"  [{label}] {send_atom_cmd(ser, cfg_cmd)}")

    # Ensure arm is at Place Ready
    api("/api/move_joints", {"joints": PLACE_READY, "duration_s": 1.4})
    time.sleep(1.7)

    # Start 50 Hz internal Atom scope
    scope_rows: list[list[float]] = []
    stop_flag = False

    def reader():
        buf = b""
        while not stop_flag:
            chunk = ser.read(ser.in_waiting or 1)
            if chunk:
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    s = line.decode("latin1", errors="ignore").strip()
                    if s.startswith("S,"):
                        parts = s.split(",")
                        if len(parts) == 10:
                            try:
                                scope_rows.append([float(x) for x in parts[1:]])
                            except ValueError:
                                pass

    ser.reset_input_buffer()
    ser.write(b"@SCOPE 1\n")
    t_rd = threading.Thread(target=reader, daemon=True)
    t_rd.start()

    api("/api/benchmark/start", {"type": "sine", "duration_s": 6.0})
    time.sleep(6.3)

    stop_flag = True
    ser.write(b"@SCOPE 0\n")
    t_rd.join(timeout=1.0)

    bench = api("/api/benchmark/data")
    m = bench["metrics"]

    # Analyze internal Atom scope (columns: 0=ms, 1=cmd0, 2=smooth0, 3=vel0, 4=qservo0, 5=meas0, 6=load0, 7=load1, 8=volt)
    stalls_40ms = 0
    load_reversals = 0
    max_servo_err = 0.0
    rms_servo_err = 0.0
    if len(scope_rows) > 20:
        arr = np.array(scope_rows)
        t_s = (arr[:, 0] - arr[0, 0]) * 1e-3
        vel = arr[:, 3]
        qservo = arr[:, 4]
        meas = arr[:, 5]
        load0 = arr[:, 6]
        servo_err = qservo - meas
        rms_servo_err = float(np.sqrt(np.mean(servo_err ** 2)))
        max_servo_err = float(np.max(np.abs(servo_err)))

        # Count stalls >= 40ms while |vel| > 8 dps
        run_len = 0
        for k in range(1, len(arr)):
            if abs(vel[k]) > 8.0 and abs(meas[k] - meas[k - 1]) < 0.02:
                run_len += 1
            else:
                if run_len >= 2:
                    stalls_40ms += 1
                run_len = 0

        # Count active reverse braking during negative sweep (t in 3.6..4.8s, vel < -8 dps, load0 > 0)
        neg_mask = (t_s >= 3.6) & (t_s <= 4.8) & (vel < -8.0)
        neg_loads = load0[neg_mask]
        load_reversals = int(np.sum(neg_loads > 0))

    print(f"  => {label:22s} | RMS={m['rms_err_deg']:4.2f} deg | Jerk={m['jerk_rms']:5.1f} | stalls={stalls_40ms} | rev_brake={load_reversals} | servo_err_rms={rms_servo_err:.2f} (max={max_servo_err:.2f})")
    return {
        "label": label,
        "cfg": cfg_cmd,
        "pid": pid_cmd,
        "metrics": m,
        "stalls_40ms": stalls_40ms,
        "load_reversals": load_reversals,
        "rms_servo_err": round(rms_servo_err, 3),
        "max_servo_err": round(max_servo_err, 3),
        "scope_n": len(scope_rows),
    }


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "software"
    ser = serial.Serial()
    ser.port = "COM10"
    ser.baudrate = 115200
    ser.timeout = 0.05
    ser.dtr = False
    ser.rts = False
    ser.open()
    time.sleep(0.2)

    results = []
    if mode == "software":
        tests = [
            # Step 1a: Velocity feedforward only (gspd=0, ACC=0)
            ("S1_vff1.0_kv0.00",   "@CFG 1.0 16.0 0.000 0.00 0 1.30 220 0", None),
            # Step 1b: Velocity feedforward + servo proportional lag feedforward (kv=0.04s)
            ("S1_vff1.0_kv0.04",   "@CFG 1.0 16.0 0.040 0.00 0 1.30 220 0", None),
            # Step 2a: Engage STS3215 closed-loop speed PI (gspd=1, ACC=0, mult=1.25, min=180)
            ("S2_gspd_1.25_m180",  "@CFG 1.0 16.0 0.030 0.00 1 1.25 180 0", None),
            # Step 2b: Tighter STS3215 speed PI (gspd=1, ACC=0, mult=1.10, min=120)
            ("S2_gspd_1.10_m120",  "@CFG 1.0 16.0 0.030 0.00 1 1.10 120 0", None),
        ]
    elif mode == "j1pid":
        tests = [
            # Step 3a: Soften J1 D (32->16) & punch (16->6) with vff=1.0, kv=0.03, gspd=0
            ("S3_J1_P32_D16_pu6",  "@CFG 1.0 16.0 0.030 0.00 0 1.30 220 0", "@J1PID 32 16 0 6"),
            # Step 3b: Slightly lower P & D + small I=1 (P=26, D=12, I=1, punch=6)
            ("S3_J1_P26_D12_I1",   "@CFG 1.0 16.0 0.030 0.00 0 1.30 220 0", "@J1PID 26 12 1 6"),
            # Step 3c: Same with closed-loop speed PI
            ("S3_J1_P26_D12_gspd", "@CFG 1.0 16.0 0.030 0.00 1 1.15 120 0", "@J1PID 26 12 1 6"),
        ]
    else:
        tests = []

    for label, cfg, pid in tests:
        results.append(run_single_t3(ser, label, cfg, pid))

    # Return Home safely
    api("/api/move_joints", {"joints": HOME, "duration_s": 1.4})
    time.sleep(1.6)
    ser.close()

    with open(r"c:\dev\GitHub\intellar-robotics\docs\diagnostics\tune_t3_results.json", "w") as f:
        json.dump(results, f, indent=2)
    print("\nSaved results to docs/diagnostics/tune_t3_results.json")


if __name__ == "__main__":
    main()
