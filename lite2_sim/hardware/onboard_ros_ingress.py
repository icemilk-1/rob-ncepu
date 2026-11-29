#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""ROS Melodic ingress for the shared Python 3 navigation runtime.

The ROS process owns sensor subscriptions and timestamped TF lookups. A local
Unix socket carries bounded, coalesced snapshots to the navigation runtime.
Candidates are published as diagnostic String messages only. This process has
no SDK transport and never publishes a velocity command topic.
"""
from __future__ import print_function

import argparse
import array
import base64
from collections import deque
import ctypes
import errno
import json
import math
import os
import signal
import socket
import threading
import time

try:
    from perception_config import LOCALIZATION_MAX_AGE_S, load as load_perception_config
except ImportError:
    from lite2_sim.hardware.perception_config import LOCALIZATION_MAX_AGE_S, load as load_perception_config

try:
    import pose_gate
except ImportError:
    from lite2_sim.hardware import pose_gate

try:
    import map_ipc
except ImportError:
    from lite2_sim.hardware import map_ipc


SCHEMA = 'lite2-onboard-ipc-v1'
CANDIDATE_TOPIC = '/airace/onboard/candidate'
STATUS_TOPIC = '/airace/onboard/ingress_status'
MAX_CANDIDATE_BYTES = 128 * 1024  # per frame; a coalesced batch is split first


class Timespec(ctypes.Structure):
    _fields_ = [('seconds', ctypes.c_long), ('nanoseconds', ctypes.c_long)]


_clock = None


def monotonic():
    global _clock
    if hasattr(time, 'monotonic'):
        return time.monotonic()
    if _clock is None:
        _clock = ctypes.CDLL('librt.so.1', use_errno=True).clock_gettime
        _clock.argtypes = [ctypes.c_int, ctypes.POINTER(Timespec)]
    value = Timespec()
    if _clock(1, ctypes.byref(value)) != 0:
        raise RuntimeError('CLOCK_MONOTONIC unavailable')
    return value.seconds + value.nanoseconds * 1e-9


def finite(value):
    return not math.isnan(value) and not math.isinf(value)


def source_age(stamp, ros_now):
    """Retain the source clock domain and reject uninitialized source stamps."""
    stamp = float(stamp)
    now = float(ros_now)
    if not finite(stamp) or not finite(now) or stamp <= 0:
        raise ValueError('invalid_source_stamp')
    return now - stamp


class LatestSnapshots(object):
    """At most one pending message per stream, independent of producer rate."""

    ORDER = ('task', 'heartbeat', 'detection', 'state', 'execution', 'localization', 'sensors', 'status', 'map', 'local_map')

    def __init__(self):
        self.condition = threading.Condition()
        self.pending = {}
        self.tasks = deque()
        self.replaced = {}

    def put(self, kind, item):
        if kind not in self.ORDER:
            raise ValueError('unsupported_snapshot_type')
        with self.condition:
            if kind == 'task':
                if len(self.tasks) >= 32:
                    command = str((item.get('data') or {}).get('command', '')).upper()
                    if command in ('PAUSE', 'CANCEL'):
                        self.tasks.clear()
                    else:
                        raise ValueError('onboard_task_queue_full')
                self.tasks.append(item)
                self.condition.notify()
                return
            if kind in self.pending:
                self.replaced[kind] = self.replaced.get(kind, 0) + 1
            self.pending[kind] = item
            self.condition.notify()

    def take(self, timeout=.1):
        with self.condition:
            if not self.pending and not self.tasks:
                self.condition.wait(timeout)
            if self.tasks:
                return self.tasks.popleft()
            for kind in self.ORDER:
                if kind in self.pending:
                    return self.pending.pop(kind)
        return None


def acquire_process_lock(path):
    """Take the singleton before ROS registration could replace a live node."""
    import fcntl
    descriptor = os.open(path, os.O_RDWR | os.O_CREAT, 0o600)
    stream = os.fdopen(descriptor, 'r+')
    try:
        fcntl.flock(stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except IOError as error:
        stream.close()
        if error.errno in (errno.EACCES, errno.EAGAIN):
            raise RuntimeError('onboard ROS ingress is already running')
        raise
    stream.seek(0)
    stream.truncate()
    stream.write(str(os.getpid()))
    stream.flush()
    return stream


def map_payload(message, received, ros_now, encode=True):
    info = message.info
    width, height = int(info.width), int(info.height)
    if width <= 0 or height <= 0 or len(message.data) != width * height:
        raise ValueError('invalid_map_dimensions')
    if not finite(float(info.resolution)) or info.resolution <= 0:
        raise ValueError('invalid_map_resolution')
    q = info.origin.orientation
    position = info.origin.position
    values = [float(value) for value in (position.x, position.y, q.x, q.y, q.z, q.w)]
    if not all(finite(value) for value in values):
        raise ValueError('invalid_map_origin')
    norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
    orientation_source = 'occupancy_grid_origin'
    # The vendor OctoMap projection is axis aligned and leaves its quaternion
    # at the ROS default. State this known source convention explicitly.
    if norm == 0.0 and message.header.frame_id.lstrip('/') == 'map':
        yaw = 0.0
        orientation_source = 'vendor_projected_map_axis_aligned_zero_quaternion'
    elif abs(norm - 1.0) <= 1e-3:
        yaw = math.degrees(math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z)))
    else:
        raise ValueError('invalid_map_quaternion')
    signed = array.array('b', message.data)
    raw = signed.tobytes() if hasattr(signed, 'tobytes') else signed.tostring()
    stamp = message.header.stamp.to_sec()
    age = source_age(stamp, ros_now)
    return dict(schema='lite2-grid-v1', name=message.header.frame_id.lstrip('/'),
                width=width, height=height, resolution=float(info.resolution),
                origin=dict(x=float(position.x), y=float(position.y), yaw_deg=yaw),
                orientation_source=orientation_source, row_order='bottom',
                data=base64.b64encode(raw).decode('ascii') if encode else raw, source_stamp_s=stamp,
                age_s=age, received_monotonic_s=received,
                session_id=0, content_revision=0, map_identity='')


def zero_candidate(reason, now):
    return dict(linear_m_s=0.0, angular_rad_s=0.0, created_monotonic_s=now,
                valid_until_monotonic_s=now, shadow=True, motion_output_enabled=False,
                reason=reason, zero_reason=reason)


def validate_candidate(payload, now):
    if not isinstance(payload, dict):
        raise ValueError('invalid_candidate')
    if payload.get('shadow') is not True or payload.get('motion_output_enabled') is not False:
        raise ValueError('shadow_contract_violation')
    linear = float(payload['linear_m_s'])
    angular = float(payload['angular_rad_s'])
    created = float(payload['created_monotonic_s'])
    expires = float(payload['valid_until_monotonic_s'])
    if not all(finite(value) for value in (linear, angular, created, expires)):
        raise ValueError('nonfinite_candidate')
    if created > now or expires < created or expires - created > .5 or now > expires:
        raise ValueError('expired_or_future_candidate')
    result = dict(payload)
    result.update(linear_m_s=linear, angular_rad_s=angular,
                  received_monotonic_s=now, candidate_ipc_latency_s=now-created)
    return result


class RosIngress(object):
    def __init__(self, args):
        # Import ROS under the native Melodic interpreter only. This also makes
        # protocol and validation helpers usable by directed non-ROS tests.
        import rospy
        import tf
        from nav_msgs.msg import Odometry, OccupancyGrid, Path
        from geometry_msgs.msg import PoseStamped
        from geometry_msgs.msg import TransformStamped
        from sensor_msgs.msg import PointCloud2, Image
        from std_msgs.msg import Header, String

        self.rospy, self.tf, self.String = rospy, tf, String
        self.Path, self.PoseStamped = Path, PoseStamped
        self.args = args
        self.stop = threading.Event()
        self.queue = LatestSnapshots()
        self.lock = threading.RLock()
        self.pending_clouds = deque(maxlen=20)
        self.pending_map = None
        self.pending_local_map = None
        self.transforms = tf.TransformListener()
        self.sequence = 0
        self.session_id = '%d-%d' % (os.getpid(), int(monotonic()*1000))
        self.last_processed_cloud = None
        self.last_localization = None
        self.map_correction = None
        self.graph_activity_received_monotonic_s = None
        # 位姿门禁（见 pose_gate.py）：默认 shadow 观测，仅当
        # AIRACE_POSE_GATE=arm 时才把越界结果转成 localization.valid=False。
        gate_mode = os.environ.get('AIRACE_POSE_GATE', 'shadow').strip().lower()
        self.pose_gate_mode = 'off' if gate_mode == 'off' else (
            'arm' if gate_mode == 'arm' else 'shadow')
        gate_shadow = self.pose_gate_mode != 'arm'
        self.correction_gate = pose_gate.CorrectionGate(shadow=gate_shadow)
        self.pose_step_gate = pose_gate.PoseStepGate(shadow=gate_shadow)
        self.map_odom_gate = pose_gate.MapOdomConsistencyGate(shadow=gate_shadow)
        self.pose_gate_result = dict(mode=self.pose_gate_mode, accepted=True,
                                     reason='', correction=None,
                                     pose_step=None, map_odom=None)
        self.sensors = {}
        self.last_depth_stamp = None
        self.stats = dict(clouds=0, matched_clouds=0, tf_rejections=0,
                          depth_dropped_timing_frames=0,
                          map_replacements=0, map_errors=0, ipc_connections=0,
                          ipc_disconnects=0, candidates=0, candidate_rejections=0)
        self.timing_samples = deque(maxlen=2000)
        self.candidate = zero_candidate('runtime_disconnected', monotonic())
        self.candidate_stopped = True
        self.preflight_started = monotonic()
        self.preflight_timeout_s = 15.0
        self.preflight = dict(state='pending', timeout_s=self.preflight_timeout_s)
        self.map_observed = False
        self.execution_observed = False
        self.map_metadata = None
        self.obstacle_metadata = None
        self.candidate_pub = rospy.Publisher(CANDIDATE_TOPIC, String, queue_size=1)
        self.status_pub = rospy.Publisher(STATUS_TOPIC, String, queue_size=1, latch=True)
        self.navigation_status_pub = rospy.Publisher('/airace/onboard/status', String, queue_size=1, latch=True)
        self.navigation_path_pub = rospy.Publisher('/airace/onboard/path', Path, queue_size=1, latch=True)
        self.subscriptions = [
            rospy.Subscriber('/airace/state', String, self.json_received, callback_args='state',
                             queue_size=1, tcp_nodelay=True),
            rospy.Subscriber('/airace/execution', String, self.json_received, callback_args='execution',
                             queue_size=1, tcp_nodelay=True),
            rospy.Subscriber('/airace/onboard/task', String, self.json_received, callback_args='task',
                             queue_size=10, tcp_nodelay=True),
            rospy.Subscriber('/airace/onboard/heartbeat', String, self.json_received, callback_args='heartbeat',
                             queue_size=1, tcp_nodelay=True),
            rospy.Subscriber('/rescue/detections', String, self.json_received, callback_args='detection',
                             queue_size=1, tcp_nodelay=True),
            rospy.Subscriber(args.map_topic, OccupancyGrid, self.map_received, queue_size=1,
                             buff_size=8*1024*1024, tcp_nodelay=True),
            rospy.Subscriber(args.lidar_topic, PointCloud2, self.cloud_received, queue_size=1,
                             buff_size=8*1024*1024, tcp_nodelay=True),
            rospy.Subscriber('/odom', Odometry, self.odom_received, queue_size=1, tcp_nodelay=True),
            rospy.Subscriber('/hdl_graph_slam/odom2pub', TransformStamped,
                             self.correction_received, queue_size=1, tcp_nodelay=True),
            rospy.Subscriber('/hdl_graph_slam/read_until', Header,
                             self.graph_activity_received, queue_size=1, tcp_nodelay=True),
            rospy.Subscriber(args.depth_topic, Image, self.depth_received, queue_size=1,
                             buff_size=8*1024*1024, tcp_nodelay=True),
        ]
        self.threads = []
        if args.local_map_topic:
            self.subscriptions.append(rospy.Subscriber(
                args.local_map_topic, OccupancyGrid, self.local_map_received,
                queue_size=1, buff_size=8*1024*1024, tcp_nodelay=True))
        for name, action in (('p6-ros-map', self.map_loop), ('p6-ros-input', self.input_loop),
                             ('p6-ros-localization', self.localization_loop),
                             ('p6-ros-status', self.status_loop), ('p6-local-ipc', self.ipc_loop)):
            thread = threading.Thread(target=action, name=name)
            thread.daemon = True
            thread.start()
            self.threads.append(thread)

    def enqueue(self, kind, data):
        with self.lock:
            self.sequence += 1
            envelope = dict(schema=SCHEMA, type=kind, data=data, sequence=self.sequence,
                            session_id=self.session_id, received_monotonic_s=monotonic())
        self.queue.put(kind, envelope)

    def age_limit(self, name, default):
        """Read new per-stream limits while accepting legacy test/launch args."""
        value = getattr(self.args, name, None)
        if value is None:
            value = getattr(self.args, 'sensor_max_age', default)
        return float(value)

    def json_received(self, message, kind):
        try:
            data = json.loads(message.data)
            if not isinstance(data, dict):
                return
            data['received_monotonic_s'] = monotonic()
            if kind == 'execution':
                self.execution_observed = True
                guard = data.get('obstacle_guard') or {}
                self.obstacle_metadata = dict(
                    received_monotonic_s=data['received_monotonic_s'],
                    reason=guard.get('reason'),
                    mode=guard.get('mode'),
                    source_missing=guard.get('source_missing'),
                    velocity_guard_ready=guard.get('velocity_guard_ready'))
            if kind == 'detection':
                age = self.rospy.Time.now().to_sec() - float(data['timestamp_s'])
                if not 0 <= age <= .5:
                    return
                data['source_age_at_ingress_s'] = age
            self.enqueue(kind, data)
        except (ValueError, TypeError, KeyError, OverflowError):
            return

    def map_received(self, message):
        with self.lock:
            self.map_observed = True
            self.map_metadata = dict(width=int(message.info.width), height=int(message.info.height),
                                     resolution=float(message.info.resolution),
                                     frame=message.header.frame_id,
                                     source_stamp_s=message.header.stamp.to_sec(),
                                     received_monotonic_s=monotonic())
            if self.pending_map is not None:
                self.stats['map_replacements'] += 1
            self.pending_map = (message, monotonic(), self.rospy.Time.now().to_sec())

    def local_map_received(self, message):
        with self.lock:
            self.pending_local_map = (message, monotonic(), self.rospy.Time.now().to_sec())

    def _projected_map_identity(self, payload, now):
        origin = payload.get('origin') or {}
        shape_key = (
            payload.get('width'), payload.get('height'), payload.get('resolution'),
            origin.get('x'), origin.get('y'), origin.get('yaw_deg'),
        )
        cached = getattr(self, '_map_param_cache', None)
        if cached is not None and cached[1] == shape_key and 0 <= now - cached[0] < 2.0:
            return cached[2], cached[3]
        revision = int(self.rospy.get_param('/projected_map_content_revision', 0))
        identity = str(self.rospy.get_param('/projected_map_identity', ''))
        self._map_param_cache = (now, shape_key, revision, identity)
        return revision, identity

    def map_loop(self):
        while not self.stop.wait(.025):
            with self.lock:
                item, self.pending_map = self.pending_map, None
                local, self.pending_local_map = self.pending_local_map, None
            if local is not None:
                try:
                    payload = map_payload(*local)
                    if payload['orientation_source'].startswith('vendor_'):
                        raise ValueError('invalid_local_map_orientation')
                    self.enqueue('local_map', payload)
                except (ValueError, TypeError, OverflowError) as error:
                    with self.lock:
                        self.stats['last_local_map_error'] = str(error)
            if item is None:
                continue
            try:
                message, received, ros_now = item
                payload = map_payload(message, received, ros_now, encode=False)
                # The permissive vendor quaternion convention is scoped to its
                # known projection topic. Any other source must supply a quaternion.
                if (payload['orientation_source'].startswith('vendor_') and
                        self.args.map_topic != '/projected_map'):
                    raise ValueError('unknown_map_orientation')
                # Keep explicit graph/rebuild identities so the existing
                # shared Host map callback can stop an obsolete reference path.
                if self.args.map_topic == '/projected_map':
                    revision, identity = self._projected_map_identity(payload, monotonic())
                    payload['content_revision'] = revision
                    payload['map_identity'] = identity
                self.enqueue('map', payload)
            except (ValueError, TypeError, OverflowError) as error:
                with self.lock:
                    self.stats['map_errors'] += 1
                    self.stats['last_map_error'] = str(error)

    def sensor_metadata(self, message, max_age):
        now, ros_now = monotonic(), self.rospy.Time.now().to_sec()
        stamp = message.header.stamp.to_sec()
        try:
            age = source_age(stamp, ros_now)
            valid = 0 <= age <= max_age
        except ValueError:
            age, valid = None, False
        metadata = dict(source_stamp_s=stamp, age_s=age, received_monotonic_s=now,
                        frame=message.header.frame_id, valid=valid)
        for field in ('width', 'height', 'encoding', 'step'):
            if hasattr(message, field):
                metadata[field] = getattr(message, field)
        return metadata

    def cloud_received(self, message):
        metadata = self.sensor_metadata(message, self.age_limit('lidar_max_age', .36))
        with self.lock:
            self.stats['clouds'] += 1
            self.pending_clouds.append((message.header.stamp, message.header.frame_id, metadata))
            self.sensors['lidar'] = metadata

    def depth_received(self, message):
        limit = self.age_limit('depth_max_age', .5)
        metadata = self.sensor_metadata(message, limit)
        encoding = str(getattr(message, 'encoding', ''))
        frame = str(getattr(message.header, 'frame_id', ''))
        metadata['encoding'] = encoding
        metadata['encoding_valid'] = encoding in self.args.expected_depth_encodings
        metadata['frame_valid'] = bool(frame) and (
            not self.args.expected_depth_frame or
            frame.lstrip('/') == self.args.expected_depth_frame.lstrip('/'))
        pixel_bytes = {'16UC1': 2, '32FC1': 4}.get(encoding, 0)
        image_valid = (metadata['encoding_valid'] and metadata['frame_valid'] and
                       pixel_bytes and message.width > 0 and message.height > 0 and
                       message.step >= message.width * pixel_bytes and
                       len(message.data) == message.step * message.height)
        metadata['valid'] = bool(metadata['valid'] and image_valid)
        with self.lock:
            stamp, age = metadata['source_stamp_s'], metadata['age_s']
            if (image_valid and age is not None and age >= 0 and
                    (age > limit or (self.last_depth_stamp is not None and
                                     stamp <= self.last_depth_stamp))):
                self.stats['depth_dropped_timing_frames'] += 1
                if 'depth' in self.sensors:
                    return
            if metadata['valid']:
                self.last_depth_stamp = stamp
            self.sensors['depth'] = metadata

    def odom_received(self, message):
        with self.lock:
            self.sensors['odometry'] = self.sensor_metadata(message, self.age_limit('lidar_max_age', .36))

    def correction_received(self, message):
        """Observe the graph's original correction, before any TF re-stamping."""
        metadata = self.sensor_metadata(message, self.age_limit('map_correction_max_age', 8.0))
        metadata.update(parent=message.header.frame_id, child=message.child_frame_id)
        transform = getattr(message, 'transform', None)
        translation = rotation = None
        if transform is not None:
            translation = [transform.translation.x, transform.translation.y,
                           transform.translation.z]
            rotation = [transform.rotation.x, transform.rotation.y,
                        transform.rotation.z, transform.rotation.w]
        metadata.update(translation=translation, rotation=rotation)
        source_age_s = metadata['age_s']
        metadata['accepted_at_receipt'] = (
            metadata['parent'].lstrip('/') == 'map' and
            metadata['child'].lstrip('/') == 'odom' and
            source_age_s is not None and
            0.0 <= source_age_s <= self.age_limit('map_correction_max_age', 8.0))
        with self.lock:
            self.map_correction = metadata
        if (translation is not None and rotation is not None
                and metadata['parent'].lstrip('/') == 'map'
                and metadata['child'].lstrip('/') == 'odom'):
            verdict = self.correction_gate.observe(dict(
                source_stamp_s=metadata['source_stamp_s'], xyz=translation,
                quat=rotation, parent='map', child='odom',
                clock_discontinuity=bool(metadata.get('clock_discontinuity')),
                session_id=self.session_id))
            with self.lock:
                self.pose_gate_result['correction'] = verdict

    def graph_activity_received(self, message):
        """Track mapper input activity using receipt time, never read_until's future stamp.

        现场实测（2026-11-22）：read_until 的 frame_id 是
        `/rslidar_points_self_filtered`（21.5–21.8 Hz）。白名单必须覆盖它，
        否则活动时间戳永不更新（旧代码把这里串进 localization.valid，原地待命
        会被判定位无效）。
        """
        if message.frame_id not in ('/rslidar_points', '/rslidar_points_self_filtered',
                                    '/filtered_points'):
            return
        with self.lock:
            self.graph_activity_received_monotonic_s = monotonic()

    def evaluate_pose_gates(self, stamp_s, map_position, map_rotation, odom_position):
        """Run the three pose gates and return a JSON-safe verdict bundle.

        Shadow mode always keeps the pose valid; arm mode rejects only on
        magnitude violations (reordered/invalid correction samples are not a
        pose fault and never invalidate localization). Partially constructed
        instances (diagnostic tests) degrade to mode='off'.
        """
        pose_step_gate = getattr(self, 'pose_step_gate', None)
        map_odom_gate = getattr(self, 'map_odom_gate', None)
        mode = getattr(self, 'pose_gate_mode', 'off')
        if pose_step_gate is None or map_odom_gate is None:
            return dict(mode='off', accepted=True, reason='', correction=None,
                        pose_step=None, map_odom=None)
        sample = dict(source_stamp_s=stamp_s, xyz=map_position, quat=map_rotation,
                      session_id=getattr(self, 'session_id', None))
        pose_verdict = pose_step_gate.observe(sample)
        odom_verdict = map_odom_gate.observe(dict(
            source_stamp_s=stamp_s, map_xyz=map_position, odom_xyz=odom_position,
            session_id=getattr(self, 'session_id', None)))
        with self.lock:
            correction_verdict = (getattr(self, 'pose_gate_result', None)
                                  or {}).get('correction')
        blocking = (pose_gate.REASON_STEP, pose_gate.REASON_RATE,
                    pose_gate.REASON_SUSPECT, pose_gate.REASON_POSE_STEP,
                    pose_gate.REASON_MAP_ODOM_DRIFT)
        accepted = True
        reason = ''
        for verdict in (correction_verdict, pose_verdict, odom_verdict):
            if verdict is None:
                continue
            if verdict.get('accepted') is not True and verdict.get('reason') in blocking:
                accepted = False
                reason = verdict.get('reason') or 'pose_gate_rejected'
                break
        result = dict(mode=self.pose_gate_mode, accepted=accepted, reason=reason,
                      correction=correction_verdict, pose_step=pose_verdict,
                      map_odom=odom_verdict)
        with self.lock:
            self.pose_gate_result.update(result)
        return result

    def pose_gate_status(self):
        correction_gate = getattr(self, 'correction_gate', None)
        pose_step_gate = getattr(self, 'pose_step_gate', None)
        map_odom_gate = getattr(self, 'map_odom_gate', None)
        if None in (correction_gate, pose_step_gate, map_odom_gate):
            return dict(mode='off')
        with self.lock:
            result = dict(self.pose_gate_result)
        return dict(mode=self.pose_gate_mode,
                    accepted=result.get('accepted'),
                    reason=result.get('reason'),
                    correction_stats=correction_gate.stats(),
                    pose_step_stats=pose_step_gate.stats(),
                    map_odom_stats=map_odom_gate.stats())

    def correction_health(self, now=None):
        with self.lock:
            if now is None:
                now = monotonic()
            ros_now = self.rospy.Time.now().to_sec()
            stored = self.map_correction
            if stored and stored.get('accepted_at_receipt') is True:
                previous_mono = stored.get('clock_sample_monotonic_s',
                                           stored['received_monotonic_s'])
                previous_ros = stored.get('clock_sample_ros_s',
                                          stored['source_stamp_s'] + stored['age_s'])
                if now >= previous_mono:
                    elapsed_difference = (ros_now - previous_ros) - (now - previous_mono)
                    if abs(elapsed_difference) > self.age_limit('lidar_max_age', .36):
                        stored['clock_discontinuity'] = True
                    stored['clock_sample_monotonic_s'] = now
                    stored['clock_sample_ros_s'] = ros_now
            correction = None if self.map_correction is None else dict(self.map_correction)
            graph_activity = getattr(self, 'graph_activity_received_monotonic_s', None)
        if correction is None:
            return dict(map_correction_valid=False,
                        map_correction_reason='original_graph_correction_missing')
        age = correction['age_s']
        age = None if age is None else age + now - correction['received_monotonic_s']
        graph_activity_age = None if graph_activity is None else now - graph_activity
        # 建图输入活动（hdl_graph_slam read_until）是**慢诊断**：现场实测约
        # 21.7 Hz 连续发布（静止亦然），本阈值只把年龄映射成 active/idle/stale
        # 供运维观察；运动有效性只看校正样本自身质量（接收时新鲜、无 ROS 时钟
        # 跳变），graph_active 不参与。
        graph_limit = self.age_limit('graph_activity_max_age', 2.0)
        graph_warn = self.age_limit('graph_activity_warn_age', 10.0)
        graph_active = (graph_activity_age is not None and
                        0.0 <= graph_activity_age <= graph_limit)
        graph_health = ('active' if graph_active else
                        'stale' if (graph_activity_age is None or
                                    graph_activity_age > graph_warn) else 'idle')
        correction_was_fresh = correction.get('accepted_at_receipt') is True
        clock_discontinuity = correction.get('clock_discontinuity', False)
        # 诊断字段（用户 2026-11-22 选 A）：`map_correction_valid` 表达“到达时
        # 新鲜”，本字段表达“现在是否仍在窗口内”。它**不参与 valid、不锁死
        # 静止**（静止时 odom2pub 本来就可能长时间不更新），只供慢告警与排障。
        current_limit = self.age_limit('map_correction_max_age', 8.0)
        currently_fresh = (age is not None and age <= current_limit)
        valid = correction_was_fresh and not clock_discontinuity
        reason = ('original_graph_correction_valid' if valid else
                  'graph_correction_precedes_ros_clock_jump' if clock_discontinuity else
                  'original_graph_correction_invalid_at_receipt')
        return dict(map_correction_valid=valid,
                    map_correction_reason=reason,
                    map_correction_source_stamp_s=correction['source_stamp_s'],
                    map_correction_age_s=age,
                    map_correction_accepted_at_receipt=correction_was_fresh,
                    map_correction_currently_fresh=currently_fresh,
                    map_correction_current_max_age_s=current_limit,
                    graph_activity_age_s=graph_activity_age,
                    graph_activity_max_age_s=graph_limit,
                    graph_health=graph_health,
                    graph_active=graph_active)

    def localization(self):
        with self.lock:
            pending = list(self.pending_clouds)
            ros_now = self.rospy.Time.now().to_sec()
            now = monotonic()
        # TF is produced after the scan. The runtime independently checks that
        # the latest raw lidar sample meets its tighter freshness limit.
        error = None
        sample_seen = False
        for stamp, frame, metadata in reversed(pending):
            age = ros_now - stamp.to_sec()
            received_age = metadata.get('age_s')
            if (not 0 <= age <= LOCALIZATION_MAX_AGE_S or
                    received_age is None or not finite(received_age) or received_age < 0):
                continue
            sample_seen = True
            key = stamp.to_nsec()
            if self.last_processed_cloud is not None and key <= self.last_processed_cloud:
                continue
            try:
                # Every lookup uses this scan's original acquisition stamp.
                map_position, map_rotation = self.transforms.lookupTransform('map', 'base_link', stamp)
                odom_position, odom_rotation = self.transforms.lookupTransform('odom', 'base_link', stamp)
                self.transforms.lookupTransform('odom', frame, stamp)
                yaw = math.degrees(self.tf.transformations.euler_from_quaternion(map_rotation)[2])
                finished = monotonic()
                source_monotonic = metadata['received_monotonic_s'] - metadata['age_s']
                if not 0 <= finished - source_monotonic <= LOCALIZATION_MAX_AGE_S:
                    error = error or 'localization_processing_deadline'
                    continue
                payload = dict(x=float(map_position[0]), y=float(map_position[1]), yaw_deg=yaw,
                               frame='map', valid=True, exact_tf=True, reason='matched_at_cloud_stamp',
                               cloud_stamp_s=stamp.to_sec(), odom_stamp_s=stamp.to_sec(),
                               source_stamp_s=stamp.to_sec(), age_s=finished-source_monotonic,
                               pose_monotonic_s=source_monotonic, received_monotonic_s=finished,
                               odom_frame='odom', odom_child_frame='base_link',
                               odom_pose_xyz_m=list(odom_position), odom_pose_quat_xyzw=list(odom_rotation),
                               map_pose_xyz_m=list(map_position), map_pose_quat_xyzw=list(map_rotation),
                               source='exact_cloud_stamp_tf')
                payload.update(self.correction_health())
                gate_result = self.evaluate_pose_gates(
                    stamp.to_sec(), map_position, map_rotation, odom_position)
                payload['pose_gate'] = gate_result
                if (getattr(self, 'pose_gate_mode', 'off') == 'arm'
                        and gate_result.get('accepted') is not True):
                    payload.update(valid=False,
                                   reason=gate_result.get('reason') or 'pose_gate_rejected')
                with self.lock:
                    self.last_processed_cloud = key
                    self.last_localization = payload
                    self.stats['matched_clouds'] += 1
                    self.timing_samples.append(dict(source_stamp_s=stamp.to_sec(),
                        lidar_to_pose_s=payload['age_s'], tf_lookup_s=finished-now))
                self.enqueue('localization', payload)
                return
            except (self.tf.Exception, self.tf.LookupException, self.tf.ConnectivityException,
                    self.tf.ExtrapolationException) as failure:
                error = error or str(failure)
        with self.lock:
            previous = self.last_localization
            if previous and 0 <= now - previous['pose_monotonic_s'] <= LOCALIZATION_MAX_AGE_S:
                return
            self.stats['tf_rejections'] += 1
        if error is None:
            if not pending:
                error = 'missing_lidar'
            elif not sample_seen:
                error = 'stale_or_future_lidar'
            else:
                error = 'no_new_timestamp_matched_tf'
        failure = dict(valid=False, exact_tf=False, frame='map',
                     reason='no_fresh_timestamp_matched_tf', detail=error,
                     received_monotonic_s=now)
        failure.update(self.correction_health())
        self.enqueue('localization', failure)

    def publish_candidate(self, data):
        # String diagnostics cannot be connected accidentally to Twist subscribers.
        self.candidate_pub.publish(self.String(data=json.dumps(data, allow_nan=False)))

    def localization_loop(self):
        while not self.stop.wait(.025):
            self.localization()

    def status_loop(self):
        while not self.stop.is_set():
            self.write_status()
            self.stop.wait(1.)

    def sensor_snapshot(self, key, sample, now):
        item = dict(sample)
        elapsed = now - item['received_monotonic_s']
        # Keep the original age/receipt pair for the IPC receiver.
        age = None if item['age_s'] is None else item['age_s'] + elapsed
        limit = (self.age_limit('depth_max_age', .5) if key == 'depth'
                 else self.age_limit('lidar_max_age', .36))
        item.update(current_age_s=age, valid=item['valid'] and age is not None and 0 <= age <= limit)
        return item

    def input_loop(self):
        while not self.stop.wait(.025):
            with self.lock:
                now = monotonic()
                sensors = dict((key, self.sensor_snapshot(key, value, now))
                               for key, value in self.sensors.items())
                candidate_expired = now > self.candidate.get('valid_until_monotonic_s', 0)
                if candidate_expired and not self.candidate_stopped:
                    self.candidate_stopped = True
                    self.publish_candidate(zero_candidate('candidate_expired', now))
            self.enqueue('sensors', dict(sensors, received_monotonic_s=now))

    def write_status(self):
        self.update_preflight()
        with self.lock:
            report = dict(self.stats)
            report.update(received_monotonic_s=monotonic(), queue_replacements=dict(self.queue.replaced),
                          motion_output_enabled=False, shadow=True, candidate_topic=CANDIDATE_TOPIC,
                          sdk_publishers_created=0, timing_samples=list(self.timing_samples),
                          last_localization=self.last_localization,
                          preflight=dict(self.preflight))
            report.update(self.correction_health())
            report['pose_gate'] = self.pose_gate_status()
        compact = dict(report)
        samples = compact.pop('timing_samples')
        compact.update(timing_sample_count=len(samples), recent_timing_samples=samples[-10:])
        self.status_pub.publish(self.String(data=json.dumps(compact, allow_nan=False)))
        self.enqueue('status', compact)
        if self.args.report:
            temporary = self.args.report + '.tmp'
            with open(temporary, 'w') as output:
                json.dump(report, output, allow_nan=False)
            os.rename(temporary, self.args.report)

    def _published_topics(self, now):
        cached = getattr(self, '_published_topics_cache', None)
        if cached is not None and 0 <= now - cached[0] < 5.0:
            return cached[1]
        try:
            published = dict((name, types) for name, types in
                             self.rospy.get_published_topics())
        except Exception:
            published = {}
        self._published_topics_cache = (now, published)
        return published

    def update_preflight(self):
        """Collect a bounded, diagnostic-only perception startup report."""
        now = monotonic()
        topics = {}
        checks = {
            'depth': (self.args.depth_topic, 'depth' in self.sensors),
            'lidar': (self.args.lidar_topic, 'lidar' in self.sensors),
            'map': (self.args.map_topic, self.map_observed),
            'obstacle': (self.args.obstacle_topic, self.execution_observed),
        }
        obstacle_meta = dict(self.obstacle_metadata or {})
        need_master_query = (
            not all(observed for _, observed in checks.values())
            or obstacle_meta.get('source_missing') is not False
        )
        published = self._published_topics(now) if need_master_query else {}
        for name, (topic, observed) in checks.items():
            sample = None
            if name in ('depth', 'lidar') and observed:
                sample = self.sensor_snapshot(name, self.sensors[name], monotonic())
            elif name == 'map':
                sample = dict(self.map_metadata or {})
            elif name == 'obstacle':
                sample = dict(self.obstacle_metadata or {})
            if observed:
                stale = (name in ('depth', 'lidar') and
                         sample.get('valid') is False)
                if name == 'obstacle':
                    # An execution diagnostic is not itself an obstacle
                    # observation.  Only a bridge report that explicitly
                    # carries a present source can satisfy this check.
                    obstacle_observed = sample.get('source_missing') is False
                    stale = (not obstacle_observed or
                             sample.get('reason') in ('stale_observation',
                                                      'no_observation',
                                                      'not_evaluated',
                                                      'gate_disabled',
                                                      'input_error'))
                    if not obstacle_observed:
                        state = ('publisher_without_data' if topic in published
                                 else 'publisher_missing')
                    else:
                        state = 'stale_data' if stale else 'ok'
                else:
                    state = 'stale_data' if stale else 'ok'
            elif topic in published:
                state = 'publisher_without_data'
            else:
                state = 'publisher_missing'
            topics[name] = dict(topic=topic, state=state, observed=bool(observed), sample=sample)
        if all(item['state'] == 'ok' for item in topics.values()):
            state = 'ready'
        elif now - self.preflight_started >= self.preflight_timeout_s:
            state = 'timeout'
        else:
            state = 'pending'
        self.preflight = dict(state=state, started_monotonic_s=self.preflight_started,
                              checked_monotonic_s=now, timeout_s=self.preflight_timeout_s,
                              topics=topics)

    def ipc_loop(self):
        while not self.stop.is_set():
            channel = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            channel.settimeout(.2)
            reader_stop = threading.Event()
            capability = {}
            map_buffer = None
            try:
                channel.connect(self.args.socket)
                with self.lock:
                    self.stats['ipc_connections'] += 1
                reader = threading.Thread(target=self.read_candidates,
                                          args=(channel, reader_stop, capability))
                reader.daemon = True
                reader.start()
                while not self.stop.is_set() and not reader_stop.is_set():
                    item = self.queue.take(.1)
                    if item is not None:
                        # Message priority can reorder enqueue times. Assign the
                        # wire sequence here so each connection is monotonic.
                        with self.lock:
                            self.sequence += 1
                            item['sequence'] = self.sequence
                        if item['type'] == 'map':
                            token = capability.pop('map_token', None)
                            if token is not None and map_buffer is None:
                                try:
                                    map_buffer = map_ipc.GridBuffer.open_writer(token)
                                except (IOError, OSError, ValueError):
                                    pass  # this connection can still send inline maps
                            self.encode_map_frame(item, map_buffer)
                        channel.sendall((json.dumps(item, allow_nan=False) + '\n').encode('utf-8'))
            except (socket.error, ValueError):
                pass
            finally:
                reader_stop.set()
                channel.close()
                if map_buffer is not None:
                    map_buffer.close()
                with self.lock:
                    self.stats['ipc_disconnects'] += 1
                    self.candidate_stopped = True
                self.publish_candidate(zero_candidate('runtime_disconnected', monotonic()))
            self.stop.wait(.5)

    @staticmethod
    def encode_map_frame(item, map_buffer):
        payload = item['data']
        raw = payload['data']
        if map_buffer is not None and len(raw) <= map_ipc.CAPACITY:
            try:
                map_buffer.write(item['sequence'], raw)
            except (IOError, OSError):
                pass  # a concurrent read must not delay an outbound map
            else:
                del payload['data']
                payload['shared_map_bytes'] = len(raw)
                return
        payload['data'] = base64.b64encode(raw).decode('ascii')

    def read_candidates(self, channel, reader_stop, capability):
        buffer = b''
        try:
            while not self.stop.is_set() and not reader_stop.is_set():
                try:
                    chunk = channel.recv(65536)
                except socket.timeout:
                    continue
                if not chunk:
                    return
                buffer += chunk
                while b'\n' in buffer:
                    line, buffer = buffer.split(b'\n', 1)
                    # The cap applies to one frame, never to a coalesced batch:
                    # complete frames are drained here, so only the unterminated
                    # tail below can be an oversized message.
                    if len(line) > MAX_CANDIDATE_BYTES:
                        raise ValueError('oversized_candidate_message')
                    envelope = json.loads(line.decode('utf-8'))
                    kind = envelope.get('type')
                    if kind == map_ipc.CAPABILITY:
                        token = envelope.get('data')
                        if isinstance(token, type(u'')):
                            capability['map_token'] = token
                        continue
                    if kind == 'navigation_status':
                        self.navigation_status_pub.publish(self.String(data=json.dumps(
                            envelope.get('data', {}), allow_nan=False)))
                        continue
                    if kind == 'navigation_path':
                        data = envelope.get('data', {})
                        message = self.Path()
                        message.header.stamp = self.rospy.Time.now()
                        message.header.frame_id = data.get('frame_id', 'map')
                        for point in data.get('points', []):
                            pose = self.PoseStamped()
                            pose.header = message.header
                            pose.pose.position.x = float(point[0])
                            pose.pose.position.y = float(point[1])
                            pose.pose.orientation.w = 1.0
                            message.poses.append(pose)
                        self.navigation_path_pub.publish(message)
                        continue
                    if kind != 'candidate':
                        continue
                    try:
                        candidate = validate_candidate(envelope.get('data'), monotonic())
                    except (ValueError, KeyError, TypeError) as error:
                        with self.lock:
                            self.stats['candidate_rejections'] += 1
                        candidate = zero_candidate(str(error), monotonic())
                    with self.lock:
                        self.candidate = candidate
                        self.candidate_stopped = False
                        self.stats['candidates'] += 1
                    self.publish_candidate(candidate)
                # An unterminated tail that outgrows one frame is garbage or an
                # oversized producer; close exactly as before. Coalesced valid
                # frames were all consumed above and never reach this check.
                if len(buffer) > MAX_CANDIDATE_BYTES:
                    raise ValueError('oversized_candidate_message')
        except (socket.error, ValueError, TypeError):
            return
        finally:
            reader_stop.set()

    def close(self):
        self.stop.set()
        for subscription in self.subscriptions:
            subscription.unregister()
        for thread in self.threads:
            thread.join(timeout=.75)
        self.publish_candidate(zero_candidate('ingress_shutdown', monotonic()))
        self.write_status()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--socket', default='/tmp/airace-p6-ingress.sock')
    parser.add_argument('--map-topic')
    parser.add_argument('--local-map-topic', default=os.environ.get('AIRACE_LOCAL_MAP_TOPIC', ''))
    parser.add_argument('--depth-topic')
    parser.add_argument('--lidar-topic')
    parser.add_argument('--obstacle-topic')
    parser.add_argument('--sensor-max-age', type=float,
                        help='legacy override applied to depth and LiDAR')
    parser.add_argument('--depth-max-age', type=float)
    parser.add_argument('--lidar-max-age', type=float)
    parser.add_argument('--map-correction-max-age', type=float)
    parser.add_argument('--graph-activity-max-age', type=float,
                        help='mapper input activity fresh window (diagnostic only)')
    parser.add_argument('--graph-activity-warn-age', type=float,
                        help='mapper input activity slow-warn age (diagnostic only)')
    parser.add_argument('--seconds', type=float, default=0.)
    parser.add_argument('--report')
    parser.add_argument('--lock-file', default='/tmp/airace-p6-ingress.lock')
    args = parser.parse_args()
    perception = load_perception_config()
    # CLI > environment > shared JSON > built-in defaults.
    args.map_topic = args.map_topic or os.environ.get('AIRACE_MAP_TOPIC') or perception.get('map_topic', '/projected_map')
    args.depth_topic = args.depth_topic or os.environ.get('AIRACE_ONBOARD_DEPTH_TOPIC') or perception.get(
        'depth_topic', '/camera/depth/image_rect_raw')
    args.lidar_topic = args.lidar_topic or os.environ.get('AIRACE_LIDAR_TOPIC') or perception.get('lidar_topic', '/rslidar_points')
    args.obstacle_topic = args.obstacle_topic or os.environ.get('AIRACE_OBSTACLE_TOPIC') or perception.get('obstacle_topic', '/airace/obstacles')
    legacy_age = args.sensor_max_age
    args.depth_max_age = (legacy_age if legacy_age is not None else
                          args.depth_max_age if args.depth_max_age is not None else
                          float(os.environ.get('AIRACE_DEPTH_MAX_AGE_S',
                                               perception.get('depth_max_age_s', .5))))
    args.lidar_max_age = (legacy_age if legacy_age is not None else
                          args.lidar_max_age if args.lidar_max_age is not None else
                          float(os.environ.get('AIRACE_LIDAR_MAX_AGE_S',
                                               perception.get('lidar_max_age_s', .36))))
    args.map_correction_max_age = (
        args.map_correction_max_age if args.map_correction_max_age is not None else
        float(os.environ.get('AIRACE_MAP_CORRECTION_MAX_AGE_S',
                            perception.get('map_correction_max_age_s', 8.))))
    # Graph activity is a slow diagnostic and is deliberately NOT part of
    # localization.valid. 现场实测（2026-11-22，静止 21 s）：read_until
    # （frame_id=/rslidar_points_self_filtered）以 21.5–21.8 Hz 连续发布，
    # 不是“关键帧才发”；此处阈值只决定诊断字段 fresh/idle/stale。
    args.graph_activity_max_age = (
        args.graph_activity_max_age if args.graph_activity_max_age is not None else
        float(os.environ.get('AIRACE_GRAPH_ACTIVITY_MAX_AGE_S',
                            perception.get('graph_activity_max_age_s', 2.0))))
    args.graph_activity_warn_age = (
        args.graph_activity_warn_age if args.graph_activity_warn_age is not None else
        float(os.environ.get('AIRACE_GRAPH_ACTIVITY_WARN_AGE_S',
                            perception.get('graph_activity_warn_age_s', 10.0))))
    args.expected_depth_encodings = list(perception.get(
        'expected_depth_encodings', ['16UC1', '32FC1']))
    args.expected_depth_frame = perception.get('expected_depth_frame')
    for name in ('depth_max_age', 'lidar_max_age'):
        value = getattr(args, name)
        if not finite(value) or value <= 0 or value > .5:
            raise ValueError('%s must be in (0, .5] seconds' % name)
    if args.map_correction_max_age <= 0 or not finite(args.map_correction_max_age):
        raise ValueError('map_correction_max_age must be finite and positive')
    for name in ('graph_activity_max_age', 'graph_activity_warn_age'):
        value = getattr(args, name)
        if not finite(value) or value <= 0 or value > 60:
            raise ValueError('%s must be in (0, 60] seconds' % name)
    if args.graph_activity_warn_age < args.graph_activity_max_age:
        raise ValueError('graph_activity_warn_age must be >= graph_activity_max_age')
    process_lock = acquire_process_lock(args.lock_file)
    import rospy
    rospy.init_node('p6_onboard_ros_ingress', disable_signals=True)
    # Private ROS parameters are the highest-priority deployment override.
    args.map_topic = rospy.get_param('~map_topic', args.map_topic)
    args.depth_topic = rospy.get_param('~depth_topic', args.depth_topic)
    args.lidar_topic = rospy.get_param('~lidar_topic', args.lidar_topic)
    args.obstacle_topic = rospy.get_param('~obstacle_topic', args.obstacle_topic)
    args.expected_depth_frame = rospy.get_param(
        '~expected_depth_frame', args.expected_depth_frame)
    args.depth_max_age = rospy.get_param('~depth_max_age_s', args.depth_max_age)
    args.lidar_max_age = rospy.get_param('~lidar_max_age_s', args.lidar_max_age)
    args.map_correction_max_age = rospy.get_param(
        '~map_correction_max_age_s', args.map_correction_max_age)
    args.graph_activity_max_age = rospy.get_param(
        '~graph_activity_max_age_s', args.graph_activity_max_age)
    args.graph_activity_warn_age = rospy.get_param(
        '~graph_activity_warn_age_s', args.graph_activity_warn_age)
    for name in ('depth_max_age', 'lidar_max_age'):
        value = getattr(args, name)
        if not finite(value) or value <= 0 or value > .5:
            raise ValueError('%s must be in (0, .5] seconds' % name)
    if args.map_correction_max_age <= 0 or not finite(args.map_correction_max_age):
        raise ValueError('map_correction_max_age must be finite and positive')
    for name in ('graph_activity_max_age', 'graph_activity_warn_age'):
        value = getattr(args, name)
        if not finite(value) or value <= 0 or value > 60:
            raise ValueError('%s must be in (0, 60] seconds' % name)
    if args.graph_activity_warn_age < args.graph_activity_max_age:
        raise ValueError('graph_activity_warn_age must be >= graph_activity_max_age')
    def stop_signal(signum, frame):
        rospy.signal_shutdown('process_signal_%s' % signum)
    signal.signal(signal.SIGINT, stop_signal)
    signal.signal(signal.SIGTERM, stop_signal)
    ingress = RosIngress(args)
    deadline = monotonic() + args.seconds if args.seconds > 0 else None
    try:
        while not rospy.is_shutdown() and (deadline is None or monotonic() < deadline):
            time.sleep(.1)
    except KeyboardInterrupt:
        pass
    finally:
        ingress.close()
        process_lock.close()


if __name__ == '__main__':
    main()
