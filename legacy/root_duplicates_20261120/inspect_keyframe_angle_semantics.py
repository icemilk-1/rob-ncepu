"""Offline keyframe angle-semantics inspector for vendor hdl_graph_slam.

Reads source text only (local tree or previously captured snippets). Never
starts ROS, never connects to a robot, and never prints full file contents.
Reports whether frontend uses acos(q.w) half-angle or AngleAxis full angle, and
whether the turns replay candidate (~17.2 deg physical) remains consistent.
"""
from __future__ import print_function

import argparse
import hashlib
import json
import math
import os
import re


FRONTEND_CANDIDATES = (
    "apps/scan_matching_odometry_nodelet.cpp",
    "src/scan_matching_odometry_nodelet.cpp",
    "apps/scan_matching_odometry_node.cpp",
)
BACKEND_CANDIDATES = (
    "include/hdl_graph_slam/keyframe_updater.hpp",
    "include/keyframe_updater.hpp",
)
ACOS_QW = re.compile(r"acos\s*\(\s*[a-zA-Z_][\w.]*\.w\s*\)")
# Nested calls like AngleAxisd(delta.linear()).angle() must still match.
ANGLE_AXIS = re.compile(r"AngleAxis[df]?\s*\(.*\)\s*\.\s*angle\s*\(")
TURNS_FRONT_PARAM = 0.15
TURNS_BACK_PARAM = 0.30


def _sha256_bytes(payload):
    digest = hashlib.sha256()
    digest.update(payload)
    return digest.hexdigest()


def _read_text(path):
    with open(path, "rb") as handle:
        raw = handle.read()
    return raw, raw.decode("utf-8", "replace")


def _classify(text):
    has_acos = bool(ACOS_QW.search(text))
    has_axis = bool(ANGLE_AXIS.search(text))
    if has_acos and not has_axis:
        return "half_angle_acos_qw"
    if has_axis and not has_acos:
        return "full_angle_axis"
    if has_acos and has_axis:
        return "mixed_ambiguous"
    return "unknown"


def _physical_deg(param, kind):
    if kind == "half_angle_acos_qw":
        # Upstream: da = acos(q.w) on a unit quaternion ~= half the rotation angle.
        return math.degrees(2.0 * float(param))
    if kind == "full_angle_axis":
        return math.degrees(float(param))
    return None


def _find_first(root, relatives):
    for relative in relatives:
        path = os.path.join(root, relative.replace("/", os.sep))
        if os.path.isfile(path):
            return path, relative
    return None, None


def inspect_text(label, relative, text, raw, expected_kind=None):
    kind = _classify(text)
    row = {
        "label": label,
        "relative": relative,
        "status": "present",
        "sha256": _sha256_bytes(raw),
        "bytes": len(raw),
        "angle_kind": kind,
        "matches_expected": (None if expected_kind is None else kind == expected_kind),
        "evidence_lines": [],
    }
    for line in text.splitlines():
        stripped = line.strip()
        if "keyframe_delta_angle" in stripped or ACOS_QW.search(stripped) or ANGLE_AXIS.search(stripped):
            if len(stripped) <= 160:
                row["evidence_lines"].append(stripped)
            if len(row["evidence_lines"]) >= 6:
                break
    return row


def inspect_tree(root):
    root = os.path.abspath(os.path.expanduser(root))
    report = {
        "schema": "lite2-keyframe-angle-semantics-v1",
        "read_only": True,
        "root": root,
        "root_exists": os.path.isdir(root),
        "frontend": {"status": "missing", "angle_kind": "unknown"},
        "backend": {"status": "missing", "angle_kind": "unknown"},
        "turns_candidate": {
            "frontend_param": TURNS_FRONT_PARAM,
            "backend_param": TURNS_BACK_PARAM,
            "assumed_physical_deg": round(math.degrees(2.0 * TURNS_FRONT_PARAM), 3),
            "frontend_physical_deg": None,
            "backend_physical_deg": None,
            "params_physically_aligned": False,
            "safe_to_interpret_as_upstream": False,
        },
        "real_robot_validated": False,
        "content_semantics_checked": True,
    }
    if not report["root_exists"]:
        return report

    front_path, front_rel = _find_first(root, FRONTEND_CANDIDATES)
    if front_path:
        raw, text = _read_text(front_path)
        report["frontend"] = inspect_text(
            "frontend", front_rel, text, raw, expected_kind="half_angle_acos_qw")
    else:
        report["frontend"]["searched"] = list(FRONTEND_CANDIDATES)

    back_path, back_rel = _find_first(root, BACKEND_CANDIDATES)
    if back_path:
        raw, text = _read_text(back_path)
        report["backend"] = inspect_text(
            "backend", back_rel, text, raw, expected_kind="full_angle_axis")
    else:
        report["backend"]["searched"] = list(BACKEND_CANDIDATES)

    turns = report["turns_candidate"]
    turns["frontend_physical_deg"] = _physical_deg(
        TURNS_FRONT_PARAM, report["frontend"].get("angle_kind"))
    turns["backend_physical_deg"] = _physical_deg(
        TURNS_BACK_PARAM, report["backend"].get("angle_kind"))
    front_ok = report["frontend"].get("angle_kind") == "half_angle_acos_qw"
    back_ok = report["backend"].get("angle_kind") == "full_angle_axis"
    if turns["frontend_physical_deg"] is not None and turns["backend_physical_deg"] is not None:
        turns["params_physically_aligned"] = (
            abs(turns["frontend_physical_deg"] - turns["backend_physical_deg"]) < 0.05)
    turns["safe_to_interpret_as_upstream"] = bool(
        front_ok and back_ok and turns["params_physically_aligned"])
    return report


def inspect_captured_evidence(payload):
    """Build a report from previously captured acceptance snippets (no tree)."""
    sources = (payload or {}).get("source_files") or {}
    report = {
        "schema": "lite2-keyframe-angle-semantics-v1",
        "read_only": True,
        "source": "captured_evidence",
        "frontend": {"status": "missing", "angle_kind": "unknown"},
        "backend": {"status": "missing", "angle_kind": "unknown"},
        "turns_candidate": {
            "frontend_param": TURNS_FRONT_PARAM,
            "backend_param": TURNS_BACK_PARAM,
            "assumed_physical_deg": round(math.degrees(2.0 * TURNS_FRONT_PARAM), 3),
            "frontend_physical_deg": None,
            "backend_physical_deg": None,
            "params_physically_aligned": False,
            "safe_to_interpret_as_upstream": False,
        },
        "real_robot_validated": False,
        "content_semantics_checked": True,
    }
    for relative, meta in sources.items():
        lines = list(meta.get("angle_lines") or [])
        text = "\n".join(lines)
        raw = text.encode("utf-8")
        label = "backend" if "keyframe_updater" in relative.replace("\\", "/") else (
            "frontend" if "scan_matching" in relative.replace("\\", "/") else None)
        if label is None:
            continue
        expected = ("full_angle_axis" if label == "backend" else "half_angle_acos_qw")
        row = inspect_text(label, relative, text, raw, expected_kind=expected)
        row["sha256"] = meta.get("sha256") or row["sha256"]
        report[label] = row
    turns = report["turns_candidate"]
    turns["frontend_physical_deg"] = _physical_deg(
        TURNS_FRONT_PARAM, report["frontend"].get("angle_kind"))
    turns["backend_physical_deg"] = _physical_deg(
        TURNS_BACK_PARAM, report["backend"].get("angle_kind"))
    if turns["frontend_physical_deg"] is not None and turns["backend_physical_deg"] is not None:
        turns["params_physically_aligned"] = (
            abs(turns["frontend_physical_deg"] - turns["backend_physical_deg"]) < 0.05)
    turns["safe_to_interpret_as_upstream"] = bool(
        report["frontend"].get("angle_kind") == "half_angle_acos_qw"
        and report["backend"].get("angle_kind") == "full_angle_axis"
        and turns["params_physically_aligned"])
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", help="Vendor hdl_graph_slam package root")
    parser.add_argument("--from-acceptance", help="Prior acceptance JSON with source_files")
    parser.add_argument("--out", help="Optional JSON output path")
    args = parser.parse_args(argv)
    if bool(args.root) == bool(args.from_acceptance):
        parser.error("provide exactly one of --root or --from-acceptance")
    if args.root:
        report = inspect_tree(args.root)
    else:
        with open(args.from_acceptance, "r", encoding="utf-8") as handle:
            payload = json.load(handle)
        if isinstance(payload.get("result"), dict) and "source_files" in payload["result"]:
            body = payload["result"]
        elif isinstance(payload.get("provenance"), dict) and "source_files" in payload["provenance"]:
            body = payload["provenance"]
        else:
            body = payload
        report = inspect_captured_evidence(body)
    text = json.dumps(report, ensure_ascii=True, sort_keys=True, indent=2)
    if args.out:
        parent = os.path.dirname(os.path.abspath(args.out))
        if parent:
            os.makedirs(parent, exist_ok=True)
        with open(args.out, "w", encoding="utf-8") as handle:
            handle.write(text)
            handle.write("\n")
    print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
