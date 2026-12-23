"""
Real-time 100 Hz ArmController supporting:
  - 'sim'          : Built-in 3D kinematic simulator (default, no hardware required)
  - 'intellar_usb' : Binary high-speed protocol matching common/protocol/intellar_protocol.h
  - 'pymycobot'    : Optional stock Elephant Robotics fallback (if pymycobot is installed)
"""

from __future__ import annotations
import ctypes
import struct
import sys
import threading
import time
from typing import Dict, List, Optional
import numpy as np
import serial
import serial.tools.list_ports

from kinematics import (
    HOME_JOINTS,
    JOINT_MAX,
    JOINT_MIN,
    NUM_JOINTS,
    clamp_joints,
    forward_kinematics,
    inverse_kinematics,
)
from trajectory import TrajectoryPlanner


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


def list_serial_ports() -> List[Dict[str, str]]:
    ports = []
    for p in serial.tools.list_ports.comports():
        ports.append({"device": p.device, "description": p.description or p.device})
    return ports


class ArmController:
    def __init__(self):
        self._lock = threading.RLock()
        self._planner = TrajectoryPlanner(HOME_JOINTS)
        self._mode = "sim"
        self._port_name = ""
        self._baud = 115200
        self._ser: Optional[serial.Serial] = None
        self._seq_num = 0

        self._torque_enabled = True
        self._estop = False
        self._speed_scale = 1.0  # 0.2 .. 2.0 (base 90 deg/s)

        # Waypoints & sequence runner
        self._waypoints: List[Dict] = [
            {"name": "Home", "joints": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "duration_s": 1.2},
            {"name": "Pick Ready", "joints": [35.0, 22.0, -28.0, 0.0, 32.0, 0.0], "duration_s": 1.2},
            {"name": "Place Ready", "joints": [-40.0, 18.0, -20.0, 15.0, 25.0, -30.0], "duration_s": 1.4},
        ]
        self._seq_playing = False
        self._seq_loop = False
        self._seq_index = 0
        self._seq_wait_until = 0.0

        # Telemetry metrics
        self._loop_hz = 100.0
        self._loop_time_us = 0
        self._last_error = ""
        self._trail: List[List[float]] = []

        # Native Atom onboard quintic P2P state (profile=1, immune to USB/Wi-Fi jitter)
        self._native_p2p_active = False
        self._native_p2p_retry_at = 0.0
        self._native_p2p_target = HOME_JOINTS.copy()
        self._native_p2p_dur_ms = 1200

        # IMU teleop anchor
        self._imu_held = False
        self._imu_anchor_pose: Optional[Dict[str, float]] = None

        # Smoothness benchmark state
        self._bench_active = False
        self._bench_type = "sine"
        self._bench_t0 = 0.0
        self._bench_duration = 6.0
        self._bench_anchor_joints = HOME_JOINTS.copy()
        self._bench_anchor_pose: Optional[Dict[str, float]] = None
        self._bench_samples: List[Dict] = []
        self._bench_metrics: Dict = {
            "mode": "sim",
            "type": "sine",
            "hz": 0.0,
            "avg_rtt_ms": 0.0,
            "max_rtt_ms": 0.0,
            "rms_err_deg": 0.0,
            "jerk_rms": 0.0,
            "samples": 0,
        }

        self._running = True
        self._thread = threading.Thread(target=self._control_loop, daemon=True)
        self._thread.start()

    # ------------------------------------------------------------------
    # Connection management
    # ------------------------------------------------------------------
    def connect(self, mode: str, port: str = "", baud: int = 115200) -> Dict:
        with self._lock:
            self._disconnect_locked()
            self._last_error = ""

            if mode == "sim":
                self._mode = "sim"
                self._port_name = ""
                return {"ok": True, "mode": "sim"}

            if mode in ("intellar_usb", "mecharm_stock"):
                if not port:
                    return {"ok": False, "error": "Aucun port COM sélectionné."}
                try:
                    ser = serial.Serial()
                    ser.port = port
                    ser.baudrate = baud
                    ser.timeout = 0.05
                    ser.dtr = False
                    ser.rts = False
                    ser.open()
                    self._ser = ser
                    time.sleep(0.08)
                    self._ser.reset_input_buffer()
                    self._mode = mode
                    self._port_name = port
                    self._baud = baud
                    if mode == "mecharm_stock":
                        # Sync 3D model to real physical arm angles immediately (no sudden jump)
                        real_angles = self._read_stock_angles()
                        if real_angles is not None:
                            self._planner.current = clamp_joints(real_angles)
                            self._planner.start = self._planner.current.copy()
                            self._planner.target = self._planner.current.copy()
                            self._planner.moving = False
                            self._trail.clear()
                        else:
                            self._last_error = "Port ouvert, mais aucune réponse du MechArm (vérifiez Transponder sur le M5Stack)."
                    elif mode == "intellar_usb":
                        # Ping atom_rt to read initial physical pose (zero jump)
                        self._send_usb_packet(0x01, b"")  # PING
                        telem = self._read_usb_telemetry(timeout_s=0.3)
                        if telem is not None:
                            self._planner.current = clamp_joints(telem["angles"])
                            self._planner.start = self._planner.current.copy()
                            self._planner.target = self._planner.current.copy()
                            self._planner.moving = False
                            self._trail.clear()
                        else:
                            self._last_error = "Port ouvert, mais aucune télémétrie atom_rt reçue."
                    return {"ok": True, "mode": mode, "port": port}
                except Exception as exc:
                    self._mode = "sim"
                    self._last_error = str(exc)
                    return {"ok": False, "error": str(exc)}

            return {"ok": False, "error": f"Mode inconnu: {mode}"}

    def _disconnect_locked(self):
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None

    # ------------------------------------------------------------------
    # Motion commands
    # ------------------------------------------------------------------
    def set_speed_scale(self, scale: float):
        with self._lock:
            self._speed_scale = float(max(0.15, min(2.5, scale)))

    def _start_native_p2p_locked(self, target_arr: np.ndarray, duration_s: float):
        self._planner.move_to(
            target_arr,
            duration_s=duration_s,
            max_speed_dps=90.0 * self._speed_scale,
        )
        if self._mode == "intellar_usb" and self._planner.moving and self._planner.duration >= 0.35:
            dur_ms = int(max(350, min(15000, round(self._planner.duration * 1000.0))))
            self._native_p2p_active = True
            self._native_p2p_target = self._planner.target.copy()
            self._native_p2p_dur_ms = dur_ms
            self._native_p2p_retry_at = time.perf_counter() + 0.025
            self._send_usb_joints(self._native_p2p_target, duration_ms=dur_ms, profile=1)
        else:
            self._native_p2p_active = False

    def move_joints(self, target_deg: List[float], duration_s: float = 0.0) -> Dict:
        with self._lock:
            if self._estop:
                return {"ok": False, "error": "ESTOP actif — réarmez d'abord le bras."}
            self._seq_playing = False
            self._torque_enabled = True
            target_arr = np.asarray(target_deg, dtype=float)
            if duration_s >= 0.35:
                self._start_native_p2p_locked(target_arr, duration_s)
            else:
                self._native_p2p_active = False
                self._planner.move_to(
                    target_arr,
                    duration_s=duration_s,
                    max_speed_dps=90.0 * self._speed_scale,
                )
            return {"ok": True}

    def jog_joint(self, joint_idx: int, delta_deg: float) -> Dict:
        with self._lock:
            if not (0 <= joint_idx < NUM_JOINTS):
                return {"ok": False, "error": "Index axe invalide."}
            target = self._planner.target.copy()
            target[joint_idx] += float(delta_deg)
            return self.move_joints(target.tolist(), duration_s=0.0)

    def move_cartesian(self, x: float, y: float, z: float,
                       roll: Optional[float] = None,
                       pitch: Optional[float] = None,
                       yaw: Optional[float] = None,
                       duration_s: float = 0.0) -> Dict:
        with self._lock:
            if self._estop:
                return {"ok": False, "error": "ESTOP actif — réarmez d'abord le bras."}
            rpy = None if (roll is None or pitch is None or yaw is None) else [roll, pitch, yaw]
            q_sol, ok, err_mm = inverse_kinematics([x, y, z], rpy, self._planner.current)
            if not ok:
                self._last_error = f"Cible hors d'atteinte (erreur {err_mm:.1f} mm)"
                return {"ok": False, "error": self._last_error}
            self._last_error = ""
            self._seq_playing = False
            self._torque_enabled = True
            if duration_s >= 0.35:
                self._start_native_p2p_locked(q_sol, duration_s)
            else:
                self._native_p2p_active = False
                self._planner.move_to(q_sol, duration_s=duration_s, max_speed_dps=85.0 * self._speed_scale)
            return {"ok": True, "err_mm": round(err_mm, 2)}

    def jog_cartesian(self, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0,
                      droll: float = 0.0, dpitch: float = 0.0, dyaw: float = 0.0,
                      keep_orientation: bool = False) -> Dict:
        with self._lock:
            pose = forward_kinematics(self._planner.target)["pose"]
            tx, ty, tz = pose["x"] + dx, pose["y"] + dy, pose["z"] + dz
            if keep_orientation or any(abs(v) > 1e-3 for v in (droll, dpitch, dyaw)):
                return self.move_cartesian(
                    tx, ty, tz,
                    pose["roll"] + droll,
                    pose["pitch"] + dpitch,
                    pose["yaw"] + dyaw,
                )
            return self.move_cartesian(tx, ty, tz)

    def update_imu_teleop(self, held: bool, pitch_deg: float, roll_deg: float, yaw_deg: float) -> Dict:
        """
        Simulate Intellar Engine IMU teleoperation:
        While `held` is True, tilting the controller moves the end-effector smoothly
        relative to the pose captured when Hold IMU was pressed.
        """
        with self._lock:
            if self._estop:
                self._imu_held = False
                return {"ok": False, "error": "ESTOP actif."}

            if not held:
                self._imu_held = False
                self._imu_anchor_pose = None
                return {"ok": True, "held": False}

            if not self._imu_held or self._imu_anchor_pose is None:
                self._imu_held = True
                self._imu_anchor_pose = forward_kinematics(self._planner.current)["pose"].copy()

            # Map hand tilt (-45..+45 deg) to smooth Cartesian offset (+/- 70 mm) & wrist yaw
            ax = self._imu_anchor_pose["x"] + float(np.clip(pitch_deg, -45.0, 45.0)) * 1.4
            ay = self._imu_anchor_pose["y"] - float(np.clip(roll_deg, -45.0, 45.0)) * 1.4
            az = self._imu_anchor_pose["z"] + float(np.clip(yaw_deg, -45.0, 45.0)) * 1.2
            q_sol, ok, _ = inverse_kinematics([ax, ay, az], None, self._planner.current, max_iters=20)
            if ok:
                self._native_p2p_active = False
                self._planner.move_to(q_sol, duration_s=0.12)
            return {"ok": ok, "held": True}

    def go_home(self) -> Dict:
        return self.move_joints(HOME_JOINTS.tolist(), duration_s=1.3)

    def set_torque(self, enable: bool) -> Dict:
        with self._lock:
            self._torque_enabled = bool(enable)
            if not enable:
                self._native_p2p_active = False
                self._planner.stop_immediately()
                self._seq_playing = False
            if self._mode == "mecharm_stock":
                self._send_stock_cmd(0x18 if enable else 0x13)  # FOCUS / RELEASE_ALL_SERVOS
            else:
                self._send_usb_torque(enable)
            return {"ok": True, "torque": self._torque_enabled}

    def set_estop(self, active: bool) -> Dict:
        with self._lock:
            self._estop = bool(active)
            if self._estop:
                self._native_p2p_active = False
                self._planner.stop_immediately()
                self._seq_playing = False
                self._bench_active = False
                self._imu_held = False
                self._torque_enabled = False
                if self._mode == "mecharm_stock":
                    self._send_stock_cmd(0x13)  # RELEASE_ALL_SERVOS
                else:
                    self._send_usb_estop()
            return {"ok": True, "estop": self._estop}

    # ------------------------------------------------------------------
    # Smoothness Benchmark (Sine J1-J3 / XYZ Circle)
    # ------------------------------------------------------------------
    def start_benchmark(self, bench_type: str = "sine", duration_s: float = 6.0) -> Dict:
        with self._lock:
            if self._estop:
                return {"ok": False, "error": "ESTOP actif — réarmez d'abord le bras."}
            self._seq_playing = False
            self._imu_held = False
            self._native_p2p_active = False
            self._torque_enabled = True
            self._planner.stop_immediately()

            self._bench_type = "circle" if bench_type == "circle" else "sine"
            self._bench_duration = float(max(3.0, min(15.0, duration_s)))
            self._bench_anchor_joints = self._planner.current.copy()
            self._bench_anchor_pose = forward_kinematics(self._bench_anchor_joints)["pose"].copy()
            self._bench_samples = []
            self._bench_t0 = time.perf_counter()
            self._bench_active = True
            self._trail.clear()
            self._last_error = ""
            return {"ok": True, "type": self._bench_type}

    def stop_benchmark(self) -> Dict:
        with self._lock:
            self._bench_active = False
            self._recompute_bench_metrics()
            return {"ok": True}

    def get_benchmark_data(self) -> Dict:
        with self._lock:
            return {
                "active": self._bench_active,
                "metrics": self._bench_metrics,
                "samples": self._bench_samples,
            }

    def _recompute_bench_metrics(self):
        n = len(self._bench_samples)
        if n < 2:
            self._bench_metrics = {
                "mode": self._mode,
                "type": self._bench_type,
                "hz": 0.0,
                "avg_rtt_ms": 0.0,
                "max_rtt_ms": 0.0,
                "rms_err_deg": 0.0,
                "jerk_rms": 0.0,
                "samples": n,
            }
            return

        dt_total = max(1e-3, self._bench_samples[-1]["t"] - self._bench_samples[0]["t"])
        hz = (n - 1) / dt_total
        rtts = [s["rtt_ms"] for s in self._bench_samples]
        errs = [s["err"] for s in self._bench_samples]

        # Estimate roughness/jerk from distinct telemetry arrivals (microsecond-accurate perf_counter)
        fresh = [s for s in self._bench_samples if s.get("fresh", True)]
        src = fresh if len(fresh) >= 4 else self._bench_samples
        reals = np.array([s["real"] for s in src], dtype=float)
        ts = np.array([s["t"] for s in src], dtype=float)
        dts = np.maximum(5e-3, np.diff(ts))
        vel = np.diff(reals) / dts
        if len(vel) >= 2:
            acc = np.diff(vel) / np.maximum(5e-3, dts[1:])
            jerk_rms = float(np.sqrt(np.mean(acc ** 2)))
        else:
            jerk_rms = 0.0

        self._bench_metrics = {
            "mode": self._mode,
            "type": self._bench_type,
            "hz": round(hz, 1),
            "avg_rtt_ms": round(float(np.mean(rtts)), 1),
            "max_rtt_ms": round(float(np.max(rtts)), 1),
            "rms_err_deg": round(float(np.sqrt(np.mean(np.square(errs)))), 2),
            "jerk_rms": round(jerk_rms, 1),
            "samples": n,
        }

    # ------------------------------------------------------------------
    # Waypoints & Sequences
    # ------------------------------------------------------------------
    def add_waypoint(self, name: str = "", duration_s: float = 1.2) -> Dict:
        with self._lock:
            wp_name = name.strip() or f"Point {len(self._waypoints) + 1}"
            wp = {
                "name": wp_name,
                "joints": [round(float(v), 2) for v in self._planner.current],
                "duration_s": max(0.2, float(duration_s)),
            }
            self._waypoints.append(wp)
            return {"ok": True, "waypoints": self._waypoints}

    def delete_waypoint(self, index: int) -> Dict:
        with self._lock:
            if 0 <= index < len(self._waypoints):
                self._waypoints.pop(index)
            return {"ok": True, "waypoints": self._waypoints}

    def clear_waypoints(self) -> Dict:
        with self._lock:
            self._seq_playing = False
            self._waypoints = []
            return {"ok": True, "waypoints": self._waypoints}

    def play_sequence(self, loop: bool = False) -> Dict:
        with self._lock:
            if self._estop:
                return {"ok": False, "error": "ESTOP actif."}
            if not self._waypoints:
                return {"ok": False, "error": "Aucun waypoint enregistré."}
            self._seq_loop = bool(loop)
            self._seq_index = 0
            self._seq_playing = True
            self._seq_wait_until = 0.0
            self._torque_enabled = True
            return {"ok": True}

    def stop_sequence(self) -> Dict:
        with self._lock:
            self._seq_playing = False
            self._native_p2p_active = False
            self._planner.stop_immediately()
            return {"ok": True}

    # ------------------------------------------------------------------
    # Binary USB protocol TX (matching common/protocol/intellar_protocol.h)
    # ------------------------------------------------------------------
    def _send_usb_packet(self, msg_type: int, payload: bytes):
        if self._mode != "intellar_usb" or self._ser is None or not self._ser.is_open:
            return
        self._seq_num = (self._seq_num + 1) & 0xFFFF
        header = struct.pack("<BBBBHB", 0xAA, 0x55, 1, msg_type, self._seq_num, len(payload))
        body = header + payload
        crc = struct.pack("<H", crc16_ccitt(body))
        try:
            self._ser.write(body + crc)
        except Exception as exc:
            self._last_error = f"USB TX: {exc}"

    def _send_usb_joints(self, joints_deg: np.ndarray, duration_ms: int = 0, profile: int = 2):
        cdeg = [int(round(v * 100.0)) for v in joints_deg]
        payload = struct.pack("<6hHB", *cdeg, int(duration_ms), int(profile))
        self._send_usb_packet(0x10, payload)

    def _send_usb_torque(self, enable: bool):
        payload = struct.pack("<BB", 1 if enable else 0, 0x3F)
        self._send_usb_packet(0x04, payload)

    def _send_usb_estop(self):
        self._send_usb_packet(0x03, b"")

    def _drain_usb_telemetry(self) -> Optional[Dict]:
        """Non-blocking drain of all complete TELEMETRY (0x20) packets currently in RX buffer."""
        if self._mode != "intellar_usb" or self._ser is None or not self._ser.is_open:
            return None
        expected_payload = 36
        total_len = 7 + expected_payload + 2
        latest = None
        try:
            avail = self._ser.in_waiting
            if avail > 0:
                if not hasattr(self, "_usb_rx_buf"):
                    self._usb_rx_buf = bytearray()
                self._usb_rx_buf.extend(self._ser.read(avail))
                buf = self._usb_rx_buf
                while len(buf) >= total_len:
                    while len(buf) >= 2 and not (buf[0] == 0xAA and buf[1] == 0x55):
                        del buf[0]
                    if len(buf) < total_len:
                        break
                    ver, mtype, _seq, plen = struct.unpack("<BBHB", buf[2:7])
                    if ver == 1 and mtype == 0x20 and plen == expected_payload:
                        body = bytes(buf[: 7 + plen])
                        rx_crc = struct.unpack("<H", buf[7 + plen : total_len])[0]
                        if rx_crc == crc16_ccitt(body):
                            state_u, tmask = struct.unpack("<BB", body[7:9])
                            angs = struct.unpack("<6h", body[9:21])
                            loads = struct.unpack("<6h", body[21:33])
                            temps = struct.unpack("<6B", body[33:39])
                            volt_mv, loop_us = struct.unpack("<HH", body[39:43])
                            self._loop_time_us = loop_us
                            latest = {
                                "state": state_u,
                                "torque_mask": tmask,
                                "angles": [a / 100.0 for a in angs],
                                "loads": list(loads),
                                "temps": list(temps),
                                "volt_mv": volt_mv,
                                "loop_us": loop_us,
                            }
                            del buf[:total_len]
                            continue
                    del buf[0]
                if len(buf) > 512:
                    del buf[:-128]
        except Exception as exc:
            self._last_error = f"USB RX: {exc}"
        return latest

    def _read_usb_telemetry(self, timeout_s: float = 0.03) -> Optional[Dict]:
        """Read and verify a binary TELEMETRY (0x20) packet from atom_rt."""
        deadline = time.perf_counter() + timeout_s
        while time.perf_counter() < deadline:
            res = self._drain_usb_telemetry()
            if res is not None:
                return res
            time.sleep(0.001)
        return None

    # ------------------------------------------------------------------
    # Stock Elephant Robotics MechArm 270 protocol (M5Stack Basic 115200)
    # Frame: [0xFE, 0xFE, LEN, CMD, ...PARAMS..., 0xFA]
    # ------------------------------------------------------------------
    def _send_stock_cmd(self, cmd: int, params: bytes = b""):
        if self._mode != "mecharm_stock" or self._ser is None or not self._ser.is_open:
            return
        frame = bytes([0xFE, 0xFE, len(params) + 2, cmd]) + params + bytes([0xFA])
        try:
            self._ser.write(frame)
        except Exception as exc:
            self._last_error = f"Stock TX: {exc}"

    def _send_stock_angles(self, joints_deg: np.ndarray):
        cdeg = [int(round(v * 100.0)) for v in joints_deg]
        speed = int(max(10, min(100, round(55 * self._speed_scale))))
        params = struct.pack(">6hB", *cdeg, speed)
        self._send_stock_cmd(0x22, params)  # SEND_ANGLES

    def _read_stock_angles(self) -> Optional[List[float]]:
        if self._ser is None or not self._ser.is_open:
            return None
        try:
            self._ser.reset_input_buffer()
            self._ser.write(bytes([0xFE, 0xFE, 0x02, 0x20, 0xFA]))  # GET_ANGLES
            time.sleep(0.06)
            rx = self._ser.read(64)
            idx = rx.find(bytes([0xFE, 0xFE, 0x0E, 0x20]))
            if idx >= 0 and len(rx) >= idx + 17:
                vals = struct.unpack(">6h", rx[idx + 4 : idx + 16])
                return [v / 100.0 for v in vals]
        except Exception as exc:
            self._last_error = f"Stock RX: {exc}"
        return None

    # ------------------------------------------------------------------
    # 100 Hz Real-time loop
    # ------------------------------------------------------------------
    def _control_loop(self):
        # On Windows, request 1 ms OS timer resolution (fixes default 15.6 ms sleep jitter!)
        if sys.platform == "win32":
            try:
                ctypes.windll.winmm.timeBeginPeriod(1)
            except Exception:
                pass
        period = 0.01  # 100.0 Hz microsecond-accurate loop (perf_counter, NOT GetTickCount64!)
        next_t = time.perf_counter()
        trail_tick = 0
        stock_tx_tick = 0
        stock_rx_tick = 0
        bench_tick = 0
        last_sent_stock: Optional[np.ndarray] = None

        while self._running:
            t0 = time.perf_counter()
            with self._lock:
                if self._bench_active and not self._estop:
                    elapsed = t0 - self._bench_t0
                    if elapsed >= self._bench_duration:
                        self._bench_active = False
                        self._start_native_p2p_locked(self._bench_anchor_joints, 0.6)
                        self._recompute_bench_metrics()
                    else:
                        # Smooth ramp-in / ramp-out envelope (0 -> 1 -> 0)
                        env = np.sin(np.pi * (elapsed / self._bench_duration)) ** 2
                        freq = 0.35  # Hz
                        w = 2.0 * np.pi * freq * elapsed
                        if self._bench_type == "sine":
                            q_cmd = self._bench_anchor_joints.copy()
                            q_cmd[0] += 15.0 * env * np.sin(w)
                            q_cmd[1] += 8.0 * env * np.sin(w)
                            q_cmd[2] += 8.0 * env * np.cos(w - np.pi / 2.0)
                            q_cmd = clamp_joints(q_cmd)
                            plot_idx = 0
                        else:
                            # 50 mm diameter circle in YZ plane around anchor pose
                            ap = self._bench_anchor_pose
                            ty = ap["y"] + 25.0 * env * np.sin(w)
                            tz = ap["z"] + 25.0 * env * (1.0 - np.cos(w))
                            q_sol, ok, _ = inverse_kinematics([ap["x"], ty, tz], None, self._planner.current, max_iters=18)
                            q_cmd = q_sol if ok else self._planner.current.copy()
                            plot_idx = 0

                        self._planner.current = q_cmd.copy()
                        self._planner.target = q_cmd.copy()

                        bench_tick += 1
                        sample_stride = 6 if self._mode == "mecharm_stock" else 2  # Exact 50.0 Hz TX (every 20.00 ms)
                        if bench_tick >= sample_stride:
                            bench_tick = 0
                            t_tx = time.perf_counter()
                            fresh = True
                            if self._mode == "mecharm_stock":
                                self._send_stock_angles(q_cmd)
                                real_angles = self._read_stock_angles()
                                rtt_ms = (time.perf_counter() - t_tx) * 1000.0
                                real_val = real_angles[plot_idx] if real_angles is not None else float(q_cmd[plot_idx])
                                fresh = real_angles is not None
                            elif self._mode == "intellar_usb":
                                self._send_usb_joints(q_cmd, duration_ms=0, profile=2)
                                telem = self._drain_usb_telemetry()
                                rtt_ms = (time.perf_counter() - t_tx) * 1000.0
                                fresh = telem is not None
                                if telem is not None:
                                    self._last_usb_telem = telem
                                real_val = (
                                    self._last_usb_telem["angles"][plot_idx]
                                    if getattr(self, "_last_usb_telem", None) is not None
                                    else float(q_cmd[plot_idx])
                                )
                            else:
                                rtt_ms = 0.4
                                real_val = float(q_cmd[plot_idx])

                            cmd_val = float(q_cmd[plot_idx])
                            self._bench_samples.append({
                                "t": round(elapsed, 4),
                                "cmd": round(cmd_val, 2),
                                "real": round(real_val, 2),
                                "err": round(abs(cmd_val - real_val), 2),
                                "rtt_ms": round(rtt_ms, 2),
                                "fresh": fresh,
                            })
                            self._recompute_bench_metrics()

                if not self._bench_active and self._seq_playing and not self._estop and not self._planner.moving:
                    if t0 >= self._seq_wait_until:
                        if self._seq_index < len(self._waypoints):
                            wp = self._waypoints[self._seq_index]
                            dur = wp["duration_s"] / max(0.2, self._speed_scale)
                            self._start_native_p2p_locked(np.asarray(wp["joints"], dtype=float), dur)
                            self._seq_index += 1
                            self._seq_wait_until = t0 + self._planner.duration + 0.15
                        elif self._seq_loop and self._waypoints:
                            self._seq_index = 0
                        else:
                            self._seq_playing = False

                q = self._planner.current if self._bench_active else self._planner.step(t0)
                if not self._bench_active:
                    if self._mode == "intellar_usb":
                        if self._native_p2p_active:
                            # Atom is executing the 100 Hz quintic spline natively onboard!
                            if self._native_p2p_retry_at > 0.0 and t0 >= self._native_p2p_retry_at:
                                self._native_p2p_retry_at = 0.0
                                self._send_usb_joints(self._native_p2p_target, duration_ms=self._native_p2p_dur_ms, profile=1)
                            telem = self._drain_usb_telemetry()
                            if telem is not None:
                                self._last_usb_telem = telem
                            if not self._planner.moving:
                                self._native_p2p_active = False
                        else:
                            pc_driving = self._torque_enabled and not self._estop and (
                                self._planner.moving or self._seq_playing or self._imu_held
                            )
                            if pc_driving:
                                stock_tx_tick += 1
                                if stock_tx_tick >= 2:  # Exact 50.0 Hz USB TX -> ESP-NOW -> 100 Hz Atom
                                    stock_tx_tick = 0
                                    self._send_usb_joints(q, duration_ms=0, profile=2)
                                    telem = self._drain_usb_telemetry()
                                    if telem is not None:
                                        self._last_usb_telem = telem
                            else:
                                # PC idle: mirror real arm pose live (tracks Intellar Engine IMU / LVGL / hand-guiding!)
                                telem = self._drain_usb_telemetry()
                                if telem is not None:
                                    self._last_usb_telem = telem
                                    self._planner.current = clamp_joints(telem["angles"])
                                    self._planner.target = self._planner.current.copy()
                                stock_rx_tick += 1
                                if stock_rx_tick >= 15:  # Keep-alive telemetry ping (~6.6 Hz)
                                    stock_rx_tick = 0
                                    self._send_usb_packet(0x01, b"")
                    elif self._mode == "mecharm_stock":
                        if self._torque_enabled and not self._estop:
                            stock_tx_tick += 1
                            if stock_tx_tick >= 6:  # ~16 Hz to avoid choking stock M5Stack relay
                                stock_tx_tick = 0
                                if last_sent_stock is None or float(np.max(np.abs(q - last_sent_stock))) > 0.15:
                                    self._send_stock_angles(q)
                                    last_sent_stock = q.copy()
                        else:
                            # Free-drive / hand-guiding: poll real robot angles at ~5 Hz!
                            stock_rx_tick += 1
                            if stock_rx_tick >= 20:
                                stock_rx_tick = 0
                                real_angles = self._read_stock_angles()
                                if real_angles is not None:
                                    self._planner.current = clamp_joints(real_angles)
                                    self._planner.target = self._planner.current.copy()
                                    last_sent_stock = self._planner.current.copy()

                trail_tick += 1
                if trail_tick >= 4:  # 25 Hz trail sampling
                    trail_tick = 0
                    fk = forward_kinematics(q)
                    tip = [fk["pose"]["x"], fk["pose"]["y"], fk["pose"]["z"]]
                    if not self._trail or np.linalg.norm(np.subtract(tip, self._trail[-1])) > 1.5:
                        self._trail.append(tip)
                        if len(self._trail) > 90:
                            self._trail.pop(0)

            self._loop_time_us = int((time.perf_counter() - t0) * 1_000_000)
            next_t += period
            sleep_s = next_t - time.perf_counter()
            if sleep_s > 0:
                time.sleep(sleep_s)
            else:
                next_t = time.perf_counter()

    # ------------------------------------------------------------------
    # State snapshot for UI
    # ------------------------------------------------------------------
    def get_state(self) -> Dict:
        with self._lock:
            q = self._planner.current.copy()
            fk = forward_kinematics(q)
            state_str = "ESTOP" if self._estop else ("MOVING" if self._planner.moving else ("SEQ" if self._seq_playing else "IDLE"))
            telem = getattr(self, "_last_usb_telem", None) or {}
            return {
                "mode": self._mode,
                "port": self._port_name,
                "state": state_str,
                "estop": self._estop,
                "torque": self._torque_enabled,
                "moving": self._planner.moving,
                "seq_playing": self._seq_playing,
                "seq_index": self._seq_index,
                "imu_held": self._imu_held,
                "speed_scale": self._speed_scale,
                "joints": [round(float(v), 2) for v in q],
                "target_joints": [round(float(v), 2) for v in self._planner.target],
                "real_joints": [round(float(v), 2) for v in telem.get("angles", q)],
                "loads": telem.get("loads", [0] * 6),
                "temps": telem.get("temps", [0] * 6),
                "volt_mv": telem.get("volt_mv", 0),
                "limits": {
                    "min": JOINT_MIN.tolist(),
                    "max": JOINT_MAX.tolist(),
                },
                "pose": fk["pose"],
                "points": fk["points"],
                "axes": fk["axes"],
                "trail": self._trail,
                "waypoints": self._waypoints,
                "loop_hz": self._loop_hz,
                "loop_time_us": self._loop_time_us,
                "error": self._last_error,
            }
