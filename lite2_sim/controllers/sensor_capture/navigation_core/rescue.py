"""ROS-independent rescue task and target lifecycle primitives."""
from __future__ import annotations

import math


def project_depth_pixel(u, v, depth_m, intrinsics, camera_to_map):
    """Back-project one depth pixel and transform it to map coordinates.

    ``intrinsics`` contains fx/fy/cx/cy. ``camera_to_map`` is a row-major 4x4
    rigid transform. Invalid or absent depth is rejected instead of guessed.
    """
    values = (float(u), float(v), float(depth_m), *(float(intrinsics[k]) for k in ("fx", "fy", "cx", "cy")))
    if not all(math.isfinite(value) for value in values) or values[2] <= 0:
        raise ValueError("pixel and positive finite depth are required")
    fx, fy, cx, cy = values[3:]
    if fx <= 0 or fy <= 0:
        raise ValueError("camera focal lengths must be positive")
    matrix = tuple(tuple(float(value) for value in row) for row in camera_to_map)
    if (len(matrix) != 4 or any(len(row) != 4 for row in matrix)
            or not all(math.isfinite(value) for row in matrix for value in row)):
        raise ValueError("camera_to_map must be a finite 4x4 transform")
    if math.dist(matrix[3], (0., 0., 0., 1.)) > 1e-6:
        raise ValueError("camera_to_map has a non-rigid homogeneous row")
    a, b, c = (row[:3] for row in matrix[:3])
    cross = (a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0])
    if (any(abs(math.hypot(*row) - 1.) > 1e-5 for row in (a, b, c))
            or math.dist(cross, c) > 1e-5):
        raise ValueError("camera_to_map rotation must be right-handed and orthonormal")
    x, y, z = (values[2] * (values[0] - cx) / fx,
               values[2] * (values[1] - cy) / fy, values[2])
    point = tuple(row[0]*x + row[1]*y + row[2]*z + row[3] for row in matrix[:3])
    if not all(math.isfinite(value) for value in point):
        raise ValueError("nonfinite projected map point")
    return point


def camera_transform_matrix(transform, quaternion_matrix):
    """Build the 4x4 camera-to-map matrix from one image-time ROS transform.

    A rotation whose norm is not unit length (including the zero quaternion) or
    any non-finite component is rejected instead of silently normalised.
    """
    q, t = transform.rotation, transform.translation
    rotation = (q.x, q.y, q.z, q.w)
    translation = (t.x, t.y, t.z)
    if (not all(math.isfinite(value) for value in rotation + translation)
            or abs(math.hypot(*rotation) - 1.) > .01):
        raise ValueError("invalid image-time TF quaternion or translation")
    matrix = quaternion_matrix(rotation)
    matrix[:3, 3] = translation
    return matrix


class RescueTargetTracker:
    """Visual lifecycle tracker with 2-D candidates and optional 3-D location.

    Temporary detector IDs help associate short image tracks; map position is
    preferred for cross-view de-duplication. Tracks with no valid map point are
    never spatially merged with other camera tracks.
    """

    def __init__(self, min_frames=3, min_confidence=.5, merge_radius_m=.16,
                 candidate_timeout_s=1.0, target_lost_s=2.0):
        self.min_frames = int(min_frames)
        self.min_confidence = float(min_confidence)
        self.merge_radius_m = float(merge_radius_m)
        self.candidate_timeout_s = float(candidate_timeout_s)
        self.target_lost_s = float(target_lost_s)
        if (self.min_frames < 1 or not 0. <= self.min_confidence <= 1.
                or not all(math.isfinite(value) and value > 0. for value in
                           (self.merge_radius_m, self.candidate_timeout_s, self.target_lost_s))):
            raise ValueError("invalid rescue target confirmation settings")
        self._tracks = []
        self._next_id = 1
        self._camera_stamps = {}

    @staticmethod
    def _center(item):
        bbox = item.get("bbox_xyxy")
        if isinstance(bbox, (list, tuple)) and len(bbox) == 4:
            return ((float(bbox[0])+float(bbox[2]))/2, (float(bbox[1])+float(bbox[3]))/2)
        pixel = item.get("pixel")
        return tuple(float(v) for v in pixel) if isinstance(pixel, (list, tuple)) and len(pixel) == 2 else None

    def _match(self, item, camera, stamp, used, map_frame):
        eligible = [track for track in self._tracks if track["id"] not in used
                    and track["state"] != "LOST"
                    and (track["state"] in ("CONFIRMED", "REPORTED")
                         or stamp - track["last_stamp"] <= self.candidate_timeout_s)]
        track_id = item.get("track_id")
        track_id = str(track_id) if track_id is not None else None
        xyz = item.get("xyz_map")
        if xyz is not None:
            xyz = tuple(float(v) for v in xyz)
            if len(xyz) == 3 and all(math.isfinite(v) for v in xyz):
                candidates = [track for track in eligible if track["xyz_map"] is not None and
                    track["map_frame"] == map_frame and
                    not (track_id and track["last_visual_id"] and track["last_camera"] == camera
                         and track["last_visual_id"] != track_id
                         and stamp - track["last_stamp"] <= self.candidate_timeout_s) and
                    math.dist(track["xyz_map"], xyz) <= self._merge_limit(
                        track["uncertainty_m"], item.get("localization_uncertainty_m"))]
                if candidates:
                    return min(candidates, key=lambda track: math.dist(track["xyz_map"], xyz))
            else:
                xyz = None
        center = self._center(item)
        if track_id is not None and center is not None:
            candidates = [track for track in eligible if
                track["last_visual_id"] == track_id and track["last_camera"] == camera
                and (xyz is None or track["xyz_map"] is None)
                and stamp-track["last_stamp"] <= self.candidate_timeout_s
                and track["center"] is not None and math.dist(track["center"], center) < 80]
            if candidates:
                return max(candidates, key=lambda track: track["last_stamp"])
        return None

    def _merge_limit(self, previous_sigma, observed_sigma):
        # Unknown uncertainty leaves the configured geometric cap in effect.
        # Calibrated per-observation sigmas can narrow, never enlarge, that cap.
        if all(type(value) in (int, float) and math.isfinite(value) and value > 0.
               for value in (previous_sigma, observed_sigma)):
            return min(self.merge_radius_m, max(.02, 3. * math.hypot(previous_sigma, observed_sigma)))
        return self.merge_radius_m

    def update(self, frame_event, now_s=None):
        stamp = float(frame_event.get("timestamp_s"))
        now = stamp if now_s is None else float(now_s)
        camera = str(frame_event.get("source_camera", "unknown_camera"))
        map_frame = str(frame_event.get("map_frame") or "map")
        events, used = [], set()
        if not math.isfinite(stamp) or not math.isfinite(now):
            raise ValueError("vision timestamps must be finite")
        if stamp <= self._camera_stamps.get(camera, -math.inf):
            return self.expire(now)
        self._camera_stamps[camera] = stamp
        image_valid = frame_event.get("image_valid") is True
        candidates = frame_event.get("detections", ()) if image_valid else ()
        for item in candidates:
            if (frame_event.get("localization_valid") is not True
                    or str(item.get("localization_status", "")).lower() == "unlocated"):
                item = dict(item, xyz_map=None)
            if str(item.get("label", "")).lower() not in ("ball", "soccer_ball", "football", "sports_ball"):
                continue
            confidence = float(item.get("confidence", 0.0))
            if not math.isfinite(confidence) or confidence < self.min_confidence:
                continue
            track = self._match(item, camera, stamp, used, map_frame)
            if track is None:
                track = dict(id="target-%03d" % self._next_id, hits=0, confirmation_stamps=[], first_stamp=stamp,
                    last_stamp=-math.inf, confidence=confidence, state="CANDIDATE",
                    camera=camera, track_id=None if item.get("track_id") is None else str(item["track_id"]),
                    center=None, xyz_map=None, camera_xyz_m=None, depth_m=None,
                    localization_status="UNLOCATED", location_stamp=None, map_frame=None,
                    uncertainty_m=None, image_reference=None, image_bbox_xyxy=None,
                    image_confidence=None, image_label=None,
                    lost_reported=False, bbox_xyxy=None, reason="")
                self._next_id += 1
                self._tracks.append(track)
                events.append(dict(type="TargetCandidate", target_id=track["id"], timestamp_s=stamp,
                    source_camera=camera, confidence=confidence))
            if stamp <= track["last_stamp"]:
                continue
            used.add(track["id"])
            track["hits"] += 1
            recent = track["confirmation_stamps"]
            recent[:] = [prior for prior in recent if stamp - prior <= self.candidate_timeout_s]
            recent.append(stamp)
            del recent[:-max(2, self.min_frames)]
            track["last_stamp"] = stamp
            track["last_camera"] = camera
            track["last_visual_id"] = None if item.get("track_id") is None else str(item["track_id"])
            was_lost = track["lost_reported"]
            track["lost_reported"] = False
            track["confidence"] = max(track["confidence"], confidence)
            track["center"] = self._center(item) or track["center"]
            track["bbox_xyxy"] = item.get("bbox_xyxy", track["bbox_xyxy"])
            reference = item.get("image_reference") or frame_event.get("image_reference")
            if isinstance(reference, str) and reference:
                # The evidence fields below are only ever assigned together, in
                # one branch, from one detection item and one frame stamp. A
                # later frame that never carried a reference must not be able to
                # change the box/confidence paired with an earlier frame's image.
                track["image_reference"] = reference
                track["image_timestamp_s"] = stamp
                track["image_camera"] = camera
                bbox = item.get("bbox_xyxy")
                track["image_bbox_xyxy"] = ([float(value) for value in bbox]
                    if isinstance(bbox, (list, tuple)) and len(bbox) == 4
                    and all(math.isfinite(float(value)) for value in bbox) else None)
                track["image_confidence"] = confidence
                track["image_label"] = str(item.get("label", ""))
            if item.get("xyz_map") is not None and frame_event.get("localization_valid") is True:
                xyz = tuple(float(v) for v in item["xyz_map"])
                if len(xyz) == 3 and all(math.isfinite(v) for v in xyz):
                    track["xyz_map"] = xyz
                    track["camera_xyz_m"] = item.get("camera_xyz_m")
                    track["depth_m"] = item.get("depth_m")
                    track["uncertainty_m"] = item.get("localization_uncertainty_m")
                    track["localization_status"] = "LOCATED"
                    track["location_stamp"] = stamp
                    track["map_frame"] = map_frame
                    track["location_camera"] = camera
            track["reason"] = str(item.get("reason", frame_event.get("reason", "")))
            if len(recent) == 2 and track["state"] == "CANDIDATE":
                track["state"] = "VERIFYING"
                events.append(dict(type="VerificationRequested", target_id=track["id"],
                    localization_valid=track["location_stamp"] == stamp,
                    timestamp_s=stamp, source_camera=camera, confidence=track["confidence"]))
            if len(recent) >= self.min_frames and track["state"] not in ("CONFIRMED", "REPORTED"):
                if track["state"] == "VERIFYING":
                    events.append(dict(type="VerificationCompleted", target_id=track["id"],
                        timestamp_s=stamp, source_camera=camera, confirmed=True))
                track["state"] = "CONFIRMED"
                events.append(dict(type="TargetConfirmed", target_id=track["id"],
                    timestamp_s=stamp, source_camera=camera, confidence=track["confidence"],
                    confirming_frames=len(recent)))
            if track["location_stamp"] == stamp:
                events.append(dict(type="TargetLocated", target_id=track["id"], timestamp_s=stamp,
                    source_camera=camera, xyz_map=list(track["xyz_map"]), depth_m=track["depth_m"],
                    camera_xyz_m=track["camera_xyz_m"], map_frame=map_frame))
                events[-1]["uncertainty_m"] = track["uncertainty_m"]
                events[-1]["point_semantics"] = item.get("point_semantics",
                    "visible_surface_projection_not_ball_center")
            if was_lost:
                events.append(dict(type="TargetReacquired", target_id=track["id"],
                    timestamp_s=stamp, source_camera=camera, reported=track["state"] == "REPORTED"))
        events.extend(self.expire(now))
        return events

    def expire(self, now):
        """Advance target lifetimes independently of incoming detections."""
        events = []
        for track in self._tracks:
            gap = now - track["last_stamp"]
            if track["state"] in ("CANDIDATE", "VERIFYING") and gap > self.candidate_timeout_s:
                track["state"] = "LOST"
                events.append(dict(type="TargetLost", target_id=track["id"], timestamp_s=now,
                    source_camera=track["camera"], reason="candidate_timeout"))
            elif (track["state"] in ("CONFIRMED", "REPORTED")
                    and gap > self.target_lost_s and not track["lost_reported"]):
                events.append(dict(type="TargetLost", target_id=track["id"], timestamp_s=now,
                    source_camera=track["camera"], reason="observation_timeout"))
                track["lost_reported"] = True
        return events

    def mark_reported(self, target_id, timestamp_s):
        track = next((item for item in self._tracks if item["id"] == target_id), None)
        if track is None or track["state"] not in ("CONFIRMED", "REPORTED"):
            return None
        if track["state"] == "REPORTED":
            return None
        track["state"] = "REPORTED"
        return dict(type="TargetReported", target_id=target_id, timestamp_s=float(timestamp_s),
            source_camera=track["camera"], localization_status=track["localization_status"],
            xyz_map=None if track["xyz_map"] is None else list(track["xyz_map"]),
            map_frame=track["map_frame"], location_timestamp_s=track["location_stamp"],
            location_camera=track.get("location_camera"),
            first_seen_s=track["first_stamp"], last_seen_s=track["last_stamp"],
            confidence=track["confidence"], camera_xyz_m=track["camera_xyz_m"],
            depth_m=track["depth_m"], uncertainty_m=track["uncertainty_m"],
            image_reference=track["image_reference"],
            image_timestamp_s=track.get("image_timestamp_s"),
            image_camera=track.get("image_camera"),
            temporary_track_id=track["track_id"], reason=track["reason"])

    def evidence_for(self, target_id):
        """Return the same-frame JPEG reference and its matching detection box.

        ``image_reference`` and ``image_bbox_xyxy``/``image_confidence``/
        ``image_label`` are only ever written together, from one detection item
        on one frame, so they cannot describe two different frames. A target
        that was never captured alongside an image returns ``None``; callers
        must record that as missing evidence rather than substituting a box or
        an image from another frame.
        """
        track = next((item for item in self._tracks if item["id"] == target_id), None)
        if track is None:
            return None
        return dict(target_id=target_id, image_reference=track["image_reference"],
                    image_timestamp_s=track.get("image_timestamp_s"),
                    source_camera=track.get("image_camera"),
                    bbox_xyxy=track["image_bbox_xyxy"], confidence=track["image_confidence"],
                    label=track["image_label"])

    def snapshot(self):
        return [dict(target_id=t["id"], track_id=t["track_id"], state=t["state"], hits=t["hits"],
            localization_status=t["localization_status"], xyz_map=t["xyz_map"],
            first_seen_s=t["first_stamp"], last_seen_s=t["last_stamp"],
            confidence=t["confidence"], source_camera=t["camera"],
            image_reference=t["image_reference"], uncertainty_m=t["uncertainty_m"])
            for t in self._tracks]


class RescueMission:
    """Task lifecycle shared by replay, simulator and onboard adapters."""

    STATES = {"idle", "perceiving", "selecting", "navigating", "confirming",
              "recovering", "paused", "completed", "failed", "cancelled"}

    def __init__(self, max_retries=2):
        self.max_retries = int(max_retries)
        self.state = "idle"
        self.reason = ""
        self.goal = None
        self.retries = 0
        self.results = []
        self.events = []
        self.target_states = {}

    def _set(self, state, reason=""):
        if state not in self.STATES:
            raise ValueError("unknown rescue state: " + str(state))
        self.state, self.reason = state, str(reason)
        self.events.append(dict(state=state, reason=self.reason))
        return self.snapshot()

    def start(self):
        if self.state not in ("idle", "completed", "failed", "cancelled"):
            raise RuntimeError("rescue task is already active")
        self.goal, self.retries, self.results = None, 0, []
        self.target_states = {}
        self.events.clear()
        return self._set("perceiving", "task_started")

    def select_goal(self, goal):
        if self.state not in ("perceiving", "selecting", "recovering"):
            raise RuntimeError("goal selection is invalid in " + self.state)
        if goal is None:
            return self._set("completed", "no_reachable_frontiers")
        if len(goal) < 2 or not all(math.isfinite(float(v)) for v in goal[:2]):
            raise ValueError("goal must contain finite map coordinates")
        self.goal = (float(goal[0]), float(goal[1]))
        if len(goal) > 2 and goal[2] is not None:
            yaw = float(goal[2])
            if not math.isfinite(yaw):
                raise ValueError("goal yaw must be finite when provided")
            self.goal += (yaw,)
        return self._set("navigating", "frontier_selected")

    def navigation_result(self, *, arrived, failure="", continue_search=False):
        if self.state != "navigating":
            raise RuntimeError("navigation result received outside navigation")
        if arrived:
            self.goal, self.retries = None, 0
            return self._set("perceiving", "goal_reached")
        self.retries += 1
        if self.retries > self.max_retries:
            if not continue_search:
                return self._set("failed", failure or "navigation_retries_exhausted")
            self.goal, self.retries = None, 0
        return self._set("recovering", failure or "navigation_failed")

    def target_confirmed(self, target):
        if self.state not in ("perceiving", "selecting", "navigating", "paused"):
            raise RuntimeError("target confirmation is invalid in " + self.state)
        if self.state != "paused":
            self._set("confirming", "victim_confirmed")
        record = dict(target)
        if record.get("target_id") not in {item.get("target_id") for item in self.results}:
            self.results.append(record)
        return record

    def target_located(self, target_id, xyz_map, *, map_frame="map", uncertainty_m=None):
        target = next((item for item in self.results if item.get("target_id") == target_id), None)
        if target is None:
            return None
        xyz = tuple(float(value) for value in xyz_map)
        if len(xyz) != 3 or not all(math.isfinite(value) for value in xyz):
            return None
        target.update(localization_status="LOCATED", xyz_map=list(xyz), map_frame=str(map_frame),
                      uncertainty_m=uncertainty_m)
        return dict(type="TargetLocated", target_id=target_id, xyz_map=list(xyz),
                    map_frame=str(map_frame), uncertainty_m=uncertainty_m)

    def target_reported(self, record):
        target_id = record.get("target_id")
        target = next((item for item in self.results if item.get("target_id") == target_id), None)
        if target is None:
            return None
        target.update(record)
        target["status"] = "REPORTED"
        return target

    def handle_target_event(self, event):
        """Fold perception lifecycle events into mission status without motion."""
        target_id = event.get("target_id")
        kind = event.get("type")
        if not isinstance(target_id, str) or kind not in (
                "TargetCandidate", "VerificationRequested", "VerificationCompleted",
                "TargetConfirmed", "TargetLocated", "TargetLost", "TargetReported", "TargetReacquired"):
            return None
        state = {"TargetCandidate": "CANDIDATE", "VerificationRequested": "VERIFYING",
            "VerificationCompleted": "CONFIRMED" if event.get("confirmed") else "CANDIDATE",
            "TargetConfirmed": "CONFIRMED", "TargetLocated": "LOCATED",
            "TargetLost": "LOST", "TargetReported": "REPORTED",
            "TargetReacquired": "REPORTED" if event.get("reported") else "CONFIRMED"}[kind]
        record = self.target_states.setdefault(target_id, dict(target_id=target_id,
            first_seen_s=event.get("timestamp_s"), source_camera=event.get("source_camera")))
        record.update(state=state, last_event_s=event.get("timestamp_s"),
                      source_camera=event.get("source_camera", record.get("source_camera")))
        if kind == "TargetLocated":
            record.update(xyz_map=event.get("xyz_map"), map_frame=event.get("map_frame"),
                          uncertainty_m=event.get("uncertainty_m"))
        self.events.append(dict(type=kind, target_id=target_id, timestamp_s=event.get("timestamp_s")))
        return dict(record)

    def resume_search(self):
        if self.state != "confirming":
            raise RuntimeError("only a confirmed target can resume search")
        return self._set("perceiving", "result_recorded_resume_navigation")

    def pause(self, reason="operator_pause"):
        if self.state in ("completed", "failed", "idle"):
            raise RuntimeError("inactive task cannot be paused")
        return self._set("paused", reason)

    def resume(self):
        if self.state != "paused":
            raise RuntimeError("task is not paused")
        return self._set("perceiving", "operator_resume")

    def complete(self, reason="no_reachable_frontiers"):
        if self.state in ("idle", "completed", "failed", "cancelled"):
            raise RuntimeError("inactive task cannot be completed")
        return self._set("completed", reason)

    def cancel(self, reason="operator_cancel"):
        if self.state in ("idle", "completed", "failed", "cancelled"):
            raise RuntimeError("inactive task cannot be cancelled")
        return self._set("cancelled", reason)

    def fail(self, reason):
        if self.state in ("idle", "completed", "failed", "cancelled"):
            raise RuntimeError("inactive task cannot fail")
        return self._set("failed", reason)

    def snapshot(self):
        return dict(state=self.state, reason=self.reason,
                    goal=None if self.goal is None else list(self.goal),
                    retries=self.retries, targets=list(self.results),
                    target_states=[dict(value) for value in self.target_states.values()])
