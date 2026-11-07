#!/usr/bin/env python3
"""Provenance and shape checks only; Cartesian conversion is a separate step."""
import hashlib
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
DATA = HERE.parent / "dados" / "laserscan_gazebo_20scans.json"


def reject_nonstandard_json(value):
    raise ValueError(f"Nonstandard JSON literal: {value}")


def main():
    payload = json.loads(DATA.read_text(), parse_constant=reject_nonstandard_json)
    scans = payload["scans"]
    metadata = json.loads((HERE / "run_metadata.json").read_text())
    checks = []

    def check(name, passed):
        checks.append({"name": name, "passed": bool(passed)})

    digest = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
    check("20_scans_captured", len(scans) == 20 and payload["source"]["complete"])
    check("simulation_explicit", payload["source"]["kind"] == "gazebo_simulated" and payload["source"]["hardware_measurements"] is False)
    check("720_ranges_and_intensities_per_scan", all(len(s["ranges"]) == 720 and len(s["intensities"]) == 720 for s in scans))
    check("frame_consistent", all(s["header"]["frame_id"] == "lidar_estatico/sensor_link/gpu_lidar" for s in scans))
    timestamps = [s["header"]["stamp"]["sec"] + s["header"]["stamp"]["nanosec"] * 1e-9 for s in scans]
    check("timestamps_10hz", all(abs(b - a - 0.1) < 1e-8 for a, b in zip(timestamps, timestamps[1:])))
    allowed = {"NaN", "Infinity", "-Infinity"}
    check("ranges_json_encoding", all(isinstance(r, (float, int)) and not isinstance(r, bool) and math.isfinite(r) or isinstance(r, str) and r in allowed for s in scans for r in s["ranges"]))
    check("recorded_world_hash_matches", digest(HERE / "lidar_pratica.sdf") == payload["source"]["world_sdf_sha256"])
    check("recorded_collector_hash_matches", digest(HERE / "collect_laserscan.py") == payload["source"]["collector_sha256"])
    check("recorded_runner_hash_matches", digest(HERE / "run_capture.py") == payload["source"]["run_script_sha256"])
    check("raw_capture_hash_matches", digest(DATA) == metadata["raw_capture_sha256"])
    check("owned_processes_stopped", json.loads((HERE / "cleanup_verification.json").read_text())["clean"])
    finite = [r for s in scans for r in s["ranges"] if isinstance(r, (int, float))]
    summary = {"checks": checks, "all_passed": all(c["passed"] for c in checks), "scans": len(scans), "total_ranges": sum(len(s["ranges"]) for s in scans),
               "finite_returns": len(finite), "positive_infinity": sum(r == "Infinity" for s in scans for r in s["ranges"]),
               "finite_range_min_m": min(finite), "finite_range_max_m": max(finite), "first_sim_stamp_s": timestamps[0], "last_sim_stamp_s": timestamps[-1],
               "unique_range_arrays": len({json.dumps(s["ranges"]) for s in scans}),
               "files_sha256": {str(path.relative_to(HERE.parent)): digest(path) for path in [DATA, HERE / "lidar_pratica.sdf", HERE / "collect_laserscan.py", HERE / "run_capture.py", HERE / "source_config.json", HERE / "run_metadata.json", HERE / "cleanup_verification.json"]}}
    (HERE / "capture_verification.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    print(json.dumps(summary, indent=2))
    return 0 if summary["all_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
