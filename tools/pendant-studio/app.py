"""
Intellar Robotics — Local PC Teach Pendant Studio (Flask server).

Run:
    python app.py
Then open http://127.0.0.1:5000 in your browser.
"""

from __future__ import annotations
import os
import urllib.request
from flask import Flask, jsonify, request, send_from_directory
from arm_driver import ArmController, list_serial_ports

STATIC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")
ASSETS_DIR = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "assets"))
MECHARM_DIR = os.path.join(ASSETS_DIR, "mecharm_270_m5")
MECHARM_UPSTREAM = (
    "https://raw.githubusercontent.com/elephantrobotics/mycobot_ros2/"
    "humble/mycobot_description/urdf/mecharm_270_m5"
)
MECHARM_MESHES = ["base.dae", "link1.dae", "link2.dae", "link3.dae", "link4.dae", "link5.dae", "link6.dae"]


def ensure_mecharm_assets() -> None:
    """Download official MechArm 270 DAE meshes on first run if not cached locally."""
    os.makedirs(MECHARM_DIR, exist_ok=True)
    missing = [f for f in MECHARM_MESHES if not os.path.isfile(os.path.join(MECHARM_DIR, f))]
    if not missing:
        return
    print(f"[Assets] Downloading {len(missing)} MechArm 270 mesh(es) from elephantrobotics/mycobot_ros2...")
    for fname in missing:
        url = f"{MECHARM_UPSTREAM}/{fname}"
        dst = os.path.join(MECHARM_DIR, fname)
        try:
            print(f"  -> {fname}...", end=" ", flush=True)
            urllib.request.urlretrieve(url, dst)
            print("OK")
        except Exception as exc:
            print(f"FAILED ({exc})")


app = Flask(__name__, static_folder=STATIC_DIR)
arm = ArmController()


@app.route("/")
def index():
    return send_from_directory(STATIC_DIR, "index.html")


@app.route("/static/<path:filename>")
def static_files(filename: str):
    return send_from_directory(STATIC_DIR, filename)


@app.route("/assets/<path:filename>")
def asset_files(filename: str):
    return send_from_directory(ASSETS_DIR, filename)


@app.route("/api/state", methods=["GET"])
def api_state():
    return jsonify(arm.get_state())


@app.route("/api/ports", methods=["GET"])
def api_ports():
    return jsonify({"ports": list_serial_ports()})


@app.route("/api/connect", methods=["POST"])
def api_connect():
    data = request.get_json(force=True) or {}
    return jsonify(arm.connect(
        mode=data.get("mode", "sim"),
        port=data.get("port", ""),
        baud=int(data.get("baud", 115200)),
    ))


@app.route("/api/speed", methods=["POST"])
def api_speed():
    data = request.get_json(force=True) or {}
    arm.set_speed_scale(float(data.get("scale", 1.0)))
    return jsonify({"ok": True})


@app.route("/api/move_joints", methods=["POST"])
def api_move_joints():
    data = request.get_json(force=True) or {}
    return jsonify(arm.move_joints(
        target_deg=data.get("joints", [0] * 6),
        duration_s=float(data.get("duration_s", 0.0)),
    ))


@app.route("/api/jog_joint", methods=["POST"])
def api_jog_joint():
    data = request.get_json(force=True) or {}
    return jsonify(arm.jog_joint(
        joint_idx=int(data.get("joint", 0)),
        delta_deg=float(data.get("delta", 0.0)),
    ))


@app.route("/api/jog_cartesian", methods=["POST"])
def api_jog_cartesian():
    data = request.get_json(force=True) or {}
    return jsonify(arm.jog_cartesian(
        dx=float(data.get("dx", 0.0)),
        dy=float(data.get("dy", 0.0)),
        dz=float(data.get("dz", 0.0)),
        droll=float(data.get("droll", 0.0)),
        dpitch=float(data.get("dpitch", 0.0)),
        dyaw=float(data.get("dyaw", 0.0)),
        keep_orientation=bool(data.get("keep_orientation", False)),
    ))


@app.route("/api/imu", methods=["POST"])
def api_imu():
    data = request.get_json(force=True) or {}
    return jsonify(arm.update_imu_teleop(
        held=bool(data.get("held", False)),
        pitch_deg=float(data.get("pitch", 0.0)),
        roll_deg=float(data.get("roll", 0.0)),
        yaw_deg=float(data.get("yaw", 0.0)),
    ))


@app.route("/api/home", methods=["POST"])
def api_home():
    return jsonify(arm.go_home())


@app.route("/api/torque", methods=["POST"])
def api_torque():
    data = request.get_json(force=True) or {}
    return jsonify(arm.set_torque(bool(data.get("enable", True))))


@app.route("/api/estop", methods=["POST"])
def api_estop():
    data = request.get_json(force=True) or {}
    return jsonify(arm.set_estop(bool(data.get("active", True))))


@app.route("/api/waypoints", methods=["POST"])
def api_add_waypoint():
    data = request.get_json(force=True) or {}
    return jsonify(arm.add_waypoint(
        name=str(data.get("name", "")),
        duration_s=float(data.get("duration_s", 1.2)),
    ))


@app.route("/api/waypoints/<int:idx>", methods=["DELETE"])
def api_delete_waypoint(idx: int):
    return jsonify(arm.delete_waypoint(idx))


@app.route("/api/sequence/play", methods=["POST"])
def api_play_sequence():
    data = request.get_json(force=True) or {}
    return jsonify(arm.play_sequence(loop=bool(data.get("loop", False))))


@app.route("/api/sequence/stop", methods=["POST"])
def api_stop_sequence():
    return jsonify(arm.stop_sequence())


@app.route("/api/benchmark/start", methods=["POST"])
def api_benchmark_start():
    data = request.get_json(force=True) or {}
    return jsonify(arm.start_benchmark(
        bench_type=str(data.get("type", "sine")),
        duration_s=float(data.get("duration_s", 6.0)),
    ))


@app.route("/api/benchmark/stop", methods=["POST"])
def api_benchmark_stop():
    return jsonify(arm.stop_benchmark())


@app.route("/api/benchmark/data", methods=["GET"])
def api_benchmark_data():
    return jsonify(arm.get_benchmark_data())


if __name__ == "__main__":
    ensure_mecharm_assets()
    print("============================================================")
    print(" Intellar Robotics — Local Teach Pendant Studio")
    print(" Open in browser: http://127.0.0.1:5000")
    print("============================================================")
    app.run(host="127.0.0.1", port=5000, debug=False, threaded=True)
