#!/usr/bin/env python3
"""Own and clean up only this run's Gazebo and bridge process groups."""
import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import traceback

HERE = Path(__file__).resolve().parent
TOPIC = "/mestrado_lidar_20261018/scan"
WORLD = HERE / "lidar_pratica.sdf"
DATA = HERE.parent / "dados" / "laserscan_gazebo_20scans.json"


def utc():
    return dt.datetime.now(dt.timezone.utc).isoformat()


def main():
    partition = "mestrado_lidar_20261018_" + str(os.getpid())
    env = os.environ.copy()
    env.update(ROS_DOMAIN_ID="187", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_LOCALHOST_ONLY="1", GZ_PARTITION=partition,
               GZ_IP="127.0.0.1", LIBGL_ALWAYS_SOFTWARE="1", ROS_LOG_DIR=str(HERE / "ros_logs"), GZ_LOG_PATH=str(HERE / "gz_logs"),
               ROS2CLI_NO_DAEMON="1")
    for path in (HERE / "ros_logs", HERE / "gz_logs"):
        path.mkdir(exist_ok=True)
    metadata = {"kind": "gazebo_simulated", "hardware_measurements": False, "world_name": "lidar_cartesiano_20261018",
                "description": "Static horizontal GPU LiDAR; three walls and two boxes. No sensor noise configured.",
                "world_sdf": WORLD.name, "world_sdf_sha256": hashlib.sha256(WORLD.read_bytes()).hexdigest(),
                "sensor_pose_world_xyz_rpy": [0, 0, 0.3, 0, 0, 0], "sensor_type": "gpu_lidar", "configured_update_rate_hz": 10,
                "configured_beams": 720, "configured_min_range_m": 0.1, "configured_max_range_m": 12.0,
                "coordinate_axes": {"x": "forward", "y": "left", "z": "up"},
                "obstacles": [
                    {"name": "parede_esquerda", "center_xyz": [0, 3.1, .5], "size_xyz": [8.2, .2, 1]},
                    {"name": "parede_direita", "center_xyz": [0, -3.1, .5], "size_xyz": [8.2, .2, 1]},
                    {"name": "parede_traseira", "center_xyz": [-4.1, 0, .5], "size_xyz": [.2, 6.4, 1]},
                    {"name": "caixa_frontal", "center_xyz": [3, 0, .5], "size_xyz": [1, 1, 1]},
                    {"name": "caixa_diagonal", "center_xyz": [1.5, 1.5, .5], "size_xyz": [.8, .8, 1]}],
                "environment": {k: env[k] for k in ("ROS_DOMAIN_ID", "ROS_AUTOMATIC_DISCOVERY_RANGE", "ROS_LOCALHOST_ONLY", "GZ_PARTITION", "GZ_IP", "LIBGL_ALWAYS_SOFTWARE")},
                "started_utc": utc(), "run_script_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}
    commands = []
    owned = []
    handles = []

    def run(label, argv, timeout=15):
        commands.append({"label": label, "argv": argv})
        result = subprocess.run(argv, env=env, cwd=HERE, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout)
        (HERE / (label + ".log")).write_text(result.stdout)
        return result

    def start(label, argv):
        commands.append({"label": label, "argv": argv})
        handle = (HERE / (label + ".log")).open("w")
        handles.append(handle)
        process = subprocess.Popen(argv, env=env, cwd=HERE, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True)
        owned.append((label, process))
        return process

    result_code = 1
    try:
        metadata["gazebo_sim_version"] = run("gazebo_version", ["gz", "sim", "--versions"]).stdout.strip()
        metadata["packages"] = run("package_versions", ["dpkg-query", "-W", "ros-jazzy-ros-gz-bridge", "ros-jazzy-gz-sim-vendor", "ros-jazzy-sensor-msgs", "ros-jazzy-rclpy"]).stdout.strip()
        run("system", ["bash", "-c", "cat /etc/os-release; uname -a; python3 --version"])
        validation = run("sdf_validation", ["gz", "sdf", "-k", str(WORLD)])
        if validation.returncode:
            raise RuntimeError("SDF validation failed; see sdf_validation.log")
        (HERE / "source_config.json").write_text(json.dumps(metadata, indent=2, allow_nan=False) + "\n")
        gazebo = start("gazebo", ["gz", "sim", "-s", "-r", "--headless-rendering", "-v", "3", str(WORLD)])
        bridge = start("bridge", ["ros2", "run", "ros_gz_bridge", "parameter_bridge", TOPIC + "@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan", "--ros-args", "-r", "__node:=lidar_pratica_bridge"])
        collector = start("collector", ["python3", str(HERE / "collect_laserscan.py"), "--source", str(HERE / "source_config.json"), "--output", str(DATA), "--topic", TOPIC, "--count", "20", "--warmup-seconds", "1", "--timeout-seconds", "70"])
        time.sleep(3)
        run("topic_type", ["ros2", "topic", "type", TOPIC, "--no-daemon", "--spin-time", "2"])
        run("topic_info", ["ros2", "topic", "info", TOPIC, "--verbose", "--no-daemon", "--spin-time", "2"])
        run("gazebo_topics", ["gz", "topic", "-l"])
        result_code = collector.wait(timeout=80)
        metadata["collector_exit_code"] = result_code
        metadata["gazebo_alive_at_capture_end"] = gazebo.poll() is None
        metadata["bridge_alive_at_capture_end"] = bridge.poll() is None
        if DATA.exists():
            metadata["raw_capture_sha256"] = hashlib.sha256(DATA.read_bytes()).hexdigest()
    except Exception:
        metadata["exception"] = traceback.format_exc()
        print(metadata["exception"], flush=True)
    finally:
        cleanup = []
        for label, process in reversed(owned):
            state = {"label": label, "pid": process.pid, "process_group": process.pid, "initial_poll": process.poll()}
            # Session ownership is established by start_new_session=True above.
            try:
                os.killpg(process.pid, signal.SIGTERM)
                state["sent_sigterm"] = True
            except ProcessLookupError:
                state["sent_sigterm"] = False
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                state["sent_sigkill"] = True
                process.wait(timeout=5)
            # A wrapper may have exited before its children; verify that group too.
            try:
                os.killpg(process.pid, 0)
                os.killpg(process.pid, signal.SIGKILL)
                state["remaining_group_killed"] = True
            except ProcessLookupError:
                state["remaining_group_killed"] = False
            state["exit_code"] = process.returncode
            cleanup.append(state)
        for handle in handles:
            handle.close()
        metadata.update({"finished_utc": utc(), "commands": commands, "cleanup": cleanup, "result_code": result_code})
        (HERE / "run_metadata.json").write_text(json.dumps(metadata, indent=2, allow_nan=False) + "\n")
        print(json.dumps({"result_code": result_code, "capture": str(DATA), "cleanup": cleanup}, indent=2), flush=True)
    return result_code


if __name__ == "__main__":
    raise SystemExit(main())
