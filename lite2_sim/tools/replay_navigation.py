"""Replay timestamped navigation inputs without simulator or robot control access."""

import argparse
import gzip
import json
import math
from pathlib import Path
import sys

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT))
sys.path.insert(0, str(PROJECT / "controllers/sensor_capture"))

from navigation_core.contracts import MotionObservation, NavigationObservation
from navigation_core.session import NavigationSession
from navigation_core.course import CourseSession
from navigation_core.terrain import TerrainGrid


def events_equal(expected, actual):
    """Compare structure exactly and float values at command replay tolerance."""
    if isinstance(expected, dict) and isinstance(actual, dict):
        return expected.keys() == actual.keys() and all(events_equal(expected[key], actual[key]) for key in expected)
    if isinstance(expected, (list, tuple)) and isinstance(actual, (list, tuple)):
        return len(expected) == len(actual) and all(events_equal(a, b) for a, b in zip(expected, actual))
    if isinstance(expected, float) and isinstance(actual, float):
        return math.isclose(expected, actual, rel_tol=0.0, abs_tol=1e-8)
    return expected == actual


def observation_timestamp(record):
    """Recover the exact timestamp originally handed to the controller."""
    if "observation_timestamp_s" in record:
        return record["observation_timestamp_s"]
    return (record.get("motion") or {}).get("timestamp_s", record["timestamp_s"])


def replay(run_directory, until_s=None):
    directory = Path(run_directory)
    if (directory / "log_cleanup.json").exists():
        raise ValueError("Full replay inputs were removed by log retention. See log_cleanup.json.")
    config = json.loads((directory / "config_snapshot.json").read_text(encoding="utf-8"))
    grid = TerrainGrid(config["field_size_m"], config["navigation"]["grid_resolution_m"], config["navigation"])
    course_mode = config.get("course_enabled", False)
    session = (CourseSession if course_mode else NavigationSession)(config, [*config["robot_position_m"][:2], 0.0], grid)
    local_policy = None
    if config.get("rl_policy"):
        from navigation_core.local_policy import SavedLocalPolicy
        local_policy = SavedLocalPolicy(directory / 'local_policy.zip')
    mismatches, count = 0, 0
    mismatch_details = []
    sensor_index = 0
    collision_file = directory / "collision_events.json"
    collisions = json.loads(collision_file.read_text(encoding="utf-8")) if collision_file.exists() else []
    collision_index = 0
    with open_log(directory, "navigation_inputs") as stream, open_log(directory, "sensor_observations") as sensors:
        for line in stream:
            record = json.loads(line)
            if until_s is not None and record["timestamp_s"] > until_s:
                break
            motion = MotionObservation(**record["motion"])
            if count:
                session.propagate(MotionObservation(**record.get("propagation_motion", record["motion"])), record["dt_s"])
            value = record.get("observation")
            if record.get("observation_index") is not None:
                if record["observation_index"] != sensor_index:
                    raise ValueError("Observation reference is out of order.")
                value = json.loads(next(sensors))
                sensor_index += 1
            if value is not None:
                # Legacy MuJoCo logs stored the rounded scheduler timestamp,
                # while project_cloud used motion.timestamp_s. Preserve that
                # original input (including floating-point clock boundaries).
                stamp = observation_timestamp(value)
                session.observe(NavigationObservation(stamp, value["frame_id"], value["points"],
                                                      value["valid"], value["source"], value["metadata"]))
            # The simulator applies its contact stop after execution. Replay the
            # same external stop before the following control tick.
            while (collision_index < len(collisions)
                   and collisions[collision_index]["timestamp_s"] + record["dt_s"] <= record["timestamp_s"] + 1e-8):
                session.status = "collision"
                collision_index += 1
            if local_policy is not None:
                stages = config['rl_policy'].get('stages', [])
                enabled = not stages or (course_mode and session.stage['id'] in stages)
                navigation_session = session.navigation if course_mode else session
                navigation_session.local_policy = local_policy if enabled else None
            command = session.tick(record["timestamp_s"], motion, record["cancelled"])
            values = (command.linear_x_m_s, command.angular_z_rad_s)
            course_matches = not course_mode or (record["course_stage"] == session.stage["id"] and record["course_state"] == session.state)
            if not course_matches or record["status"] != session.status or any(abs(a-b) > 1e-8 for a, b in zip(values, record["command"])):
                mismatches += 1
                if len(mismatch_details) < 20:
                    mismatch_details.append({"timestamp_s": record["timestamp_s"],
                        "expected_command": record["command"], "actual_command": values,
                        "expected_status": record["status"], "actual_status": session.status,
                        "expected_stage": record.get("course_stage"),
                        "actual_stage": session.stage["id"] if course_mode else None,
                        "course_state_matches": course_matches})
            count += 1
    events_match = True
    if course_mode and until_s is None:
        recorded_events = [json.loads(line) for line in (directory / "course_events.jsonl").read_text(encoding="utf-8").splitlines()]
        events_match = events_equal(recorded_events, session.events)
    return {"passed": mismatches == 0 and count > 0 and events_match, "frames": count, "mismatched_frames": mismatches,
            "mismatch_details": mismatch_details,
            "course_events_match": events_match,
            "result": session.status, "control_output": "recorded_values_only"}, session


def open_log(directory, name):
    compressed = directory / (name + ".jsonl.gz")
    if compressed.exists():
        return gzip.open(compressed, "rt", encoding="utf-8")
    return (directory / (name + ".jsonl")).open(encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_directory", type=Path)
    args = parser.parse_args()
    result, _ = replay(args.run_directory)
    (args.run_directory / "replay_verification.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps(result))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
