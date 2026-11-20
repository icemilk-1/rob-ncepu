#!/usr/bin/env python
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


SCHEMA = 'lite2-onboard-ipc-v1'
CANDIDATE_TOPIC = '/airace/onboard/candidate'
STATUS_TOPIC = '/airace/onboard/ingress_status'
MAX_CANDIDATE_BYTES = 128 * 1024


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

    ORDER = ('task', 'heartbeat', 'detection', 'state', 'execution', 'localization', 'sensors', 'status', 'map')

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


def map_payload(message, received, ros_now):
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
                data=base64.b64encode(raw).decode('ascii'), source_stamp_s=stamp,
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
        self.transforms = tf.TransformListener()
        self.sequence = 0
        self.session_id = '%d-%d' % (os.getpid(), int(monotonic()*1000))
        self.last_processed_cloud = None
        self.last_localization = None
        self.map_correction = None
        self.graph_activity_received_monotonic_s = None
        self.sensors = {}
        self.stats = dict(clouds=0, matched_clouds=0, tf_rejections=0,
                          map_replacements=0, map_errors=0, ipc_connections=0,
                          ipc_disconnects=0, candidates=0, candidate_rejections=0)
        self.timing_samples = deque(maxlen=2000)
        self.candidate = zero_candidate('runtime_disconnected', monotonic())
        self.candidate_stopped = True
        self.candidate_pub = rospy.Publisher(CANDIDATE_TOPIC, String, queue_size=1)
        self.status_pub = rospy.Publisher(STATUS_TOPIC, String, queue_size=1, latch=True)
        self.navigation_status_pub = rospy.Publisher('/airace/onboard/status', String, queue_size=1, latch=True)
        self.navigation_path_pub = rospy.Publisher('/airace/onboard/path', Path, queue_size=1, latch=True)
        self.subscriptions = [
            rospy.Subscriber('/airace/state', String, self.json_received, callback_args='state', queue_size=1),
            rospy.Subscriber('/airace/execution', String, self.json_received, callback_args='execution', queue_size=1),
            rospy.Subscriber('/airace/onboard/task', String, self.json_received, callback_args='task', queue_size=10),
            rospy.Subscriber('/airace/onboard/heartbeat', String, self.json_received, callback_args='heartbeat', queue_size=1),
            rospy.Subscriber('/rescue/detections', String, self.json_received, callback_args='detection', queue_size=1),
            rospy.Subscriber(args.map_topic, OccupancyGrid, self.map_received, queue_size=1,
                             buff_size=8*1024*1024, tcp_nodelay=True),
            rospy.Subscriber('/rslidar_points', PointCloud2, self.cloud_received, queue_size=1,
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
        for name, action in (('p6-ros-map', self.map_loop), ('p6-ros-input', self.input_loop),
                             ('p6-local-ipc', self.ipc_loop)):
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

    def json_received(self, message, kind):
        try:
            data = json.loads(message.data)
            if not isinstance(data, dict):
                return
            data['received_monotonic_s'] = monotonic()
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
            if self.pending_map is not None:
                self.stats['map_replacements'] += 1
            self.pending_map = (message, monotonic(), self.rospy.Time.now().to_sec())

    def map_loop(self):
        while not self.stop.wait(.025):
            with self.lock:
                item, self.pending_map = self.pending_map, None
            if item is None:
                continue
            try:
                payload = map_payload(*item)
                # The permissive vendor quaternion convention is scoped to its
                # known projection topic. Any other source must supply a quaternion.
                if (payload['orientation_source'].startswith('vendor_') and
                        self.args.map_topic != '/projected_map'):
                    raise ValueError('unknown_map_orientation')
                # Keep explicit graph/rebuild identities so the existing
                # shared Host map callback can stop an obsolete reference path.
                if self.args.map_topic == '/projected_map':
                    payload['content_revision'] = int(self.rospy.get_param(
                        '/projected_map_content_revision', 0))
                    payload['map_identity'] = str(self.rospy.get_param(
                        '/projected_map_identity', ''))
                self.enqueue('map', payload)
            except (ValueError, TypeError, OverflowError) as error:
                with self.lock:
                    self.stats['map_errors'] += 1
                    self.stats['last_map_error'] = str(error)

    def sensor_metadata(self, message):
        now, ros_now = monotonic(), self.rospy.Time.now().to_sec()
        stamp = message.header.stamp.to_sec()
        try:
            age = source_age(stamp, ros_now)
            valid = 0 <= age <= self.args.sensor_max_age
        except ValueError:
            age, valid = None, False
        return dict(source_stamp_s=stamp, age_s=age, received_monotonic_s=now,
                    frame=message.header.frame_id, valid=valid)

    def cloud_received(self, message):
        metadata = self.sensor_metadata(message)
        with self.lock:
            self.stats['clouds'] += 1
            self.pending_clouds.append((message.header.stamp, message.header.frame_id, metadata))
            self.sensors['lidar'] = metadata

    def depth_received(self, message):
        with self.lock:
            self.sensors['depth'] = self.sensor_metadata(message)

    def odom_received(self, message):
        with self.lock:
            self.sensors['odometry'] = self.sensor_metadata(message)

    def correction_received(self, message):
        """Observe the graph's original correction, before any TF re-stamping."""
        metadata = self.sensor_metadata(message)
        metadata.update(parent=message.header.frame_id, child=message.child_frame_id)
        source_age_s = metadata['age_s']
        metadata['accepted_at_receipt'] = (
            metadata['parent'].lstrip('/') == 'map' and
            metadata['child'].lstrip('/') == 'odom' and
            source_age_s is not None and
            0.0 <= source_age_s <= self.args.map_correction_max_age)
        with self.lock:
            self.map_correction = metadata

    def graph_activity_received(self, message):
        """Track mapper input activity using receipt time, never read_until's future stamp."""
        if message.frame_id not in ('/rslidar_points', '/filtered_points'):
            return
        with self.lock:
            self.graph_activity_received_monotonic_s = monotonic()

    def correction_health(self, now):
        ros_now = self.rospy.Time.now().to_sec()
        with self.lock:
            stored = self.map_correction
            if stored and stored.get('accepted_at_receipt') is True:
                previous_mono = stored.get('clock_sample_monotonic_s',
                                           stored['received_monotonic_s'])
                previous_ros = stored.get('clock_sample_ros_s',
                                          stored['source_stamp_s'] + stored['age_s'])
                if now >= previous_mono:
                    elapsed_difference = (ros_now - previous_ros) - (now - previous_mono)
                    if abs(elapsed_difference) > self.args.sensor_max_age:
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
        graph_active = (graph_activity_age is not None and
                        0.0 <= graph_activity_age <= self.args.sensor_max_age)
        correction_was_fresh = correction.get('accepted_at_receipt') is True
        clock_discontinuity = correction.get('clock_discontinuity', False)
        valid = correction_was_fresh and graph_active and not clock_discontinuity
        reason = ('original_graph_correction_and_mapper_active' if valid else
                  'graph_correction_precedes_ros_clock_jump' if clock_discontinuity else
                  'mapper_input_activity_stale' if correction_was_fresh else
                  'original_graph_correction_invalid_at_receipt')
        return dict(map_correction_valid=valid,
                    map_correction_reason=reason,
                    map_correction_source_stamp_s=correction['source_stamp_s'],
                    map_correction_age_s=age,
                    map_correction_accepted_at_receipt=correction_was_fresh,
                    graph_activity_age_s=graph_activity_age,
                    graph_active=graph_active)

    def localization(self):
        ros_now = self.rospy.Time.now().to_sec()
        now = monotonic()
        with self.lock:
            pending = list(self.pending_clouds)
        error = 'missing_lidar'
        for stamp, frame, metadata in reversed(pending):
            age = ros_now - stamp.to_sec()
            if not 0 <= age <= self.args.sensor_max_age:
                error = 'stale_or_future_lidar'
                continue
            key = stamp.to_nsec()
            if key == self.last_processed_cloud:
                return
            try:
                # Every lookup uses this scan's original acquisition stamp.
                map_position, map_rotation = self.transforms.lookupTransform('map', 'base_link', stamp)
                odom_position, odom_rotation = self.transforms.lookupTransform('odom', 'base_link', stamp)
                self.transforms.lookupTransform('odom', frame, stamp)
                yaw = math.degrees(self.tf.transformations.euler_from_quaternion(map_rotation)[2])
                finished = monotonic()
                source_monotonic = metadata['received_monotonic_s'] - metadata['age_s']
                if finished - source_monotonic > self.args.sensor_max_age:
                    error = 'localization_processing_deadline'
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
                payload.update(self.correction_health(finished))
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
                error = str(failure)
        with self.lock:
            previous = self.last_localization
            if previous and now - previous['pose_monotonic_s'] <= self.args.sensor_max_age:
                return
            self.stats['tf_rejections'] += 1
        failure = dict(valid=False, exact_tf=False, frame='map',
                     reason='no_fresh_timestamp_matched_tf', detail=error,
                     received_monotonic_s=now)
        failure.update(self.correction_health(now))
        self.enqueue('localization', failure)

    def publish_candidate(self, data):
        # String diagnostics cannot be connected accidentally to Twist subscribers.
        self.candidate_pub.publish(self.String(data=json.dumps(data, allow_nan=False)))

    def input_loop(self):
        next_status = 0.
        while not self.stop.wait(.025):
            self.localization()
            now = monotonic()
            with self.lock:
                sensors = dict((key, dict(value)) for key, value in self.sensors.items())
                for item in sensors.values():
                    elapsed = now - item['received_monotonic_s']
                    # Keep the original age/receipt pair. The receiver advances
                    # that age on its own monotonic clock exactly once.
                    current_age = None if item['age_s'] is None else item['age_s'] + elapsed
                    item['current_age_s'] = current_age
                    item['valid'] = (item['valid'] and current_age is not None and
                                     0 <= current_age <= self.args.sensor_max_age)
                candidate_expired = now > self.candidate.get('valid_until_monotonic_s', 0)
                if candidate_expired and not self.candidate_stopped:
                    self.candidate_stopped = True
                    self.publish_candidate(zero_candidate('candidate_expired', now))
            self.enqueue('sensors', dict(sensors, received_monotonic_s=now))
            if now >= next_status:
                next_status = now + 1.
                self.write_status()

    def write_status(self):
        with self.lock:
            report = dict(self.stats)
            report.update(received_monotonic_s=monotonic(), queue_replacements=dict(self.queue.replaced),
                          motion_output_enabled=False, shadow=True, candidate_topic=CANDIDATE_TOPIC,
                          sdk_publishers_created=0, timing_samples=list(self.timing_samples),
                          last_localization=self.last_localization)
            report.update(self.correction_health(monotonic()))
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

    def ipc_loop(self):
        while not self.stop.is_set():
            channel = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            channel.settimeout(.2)
            reader_stop = threading.Event()
            try:
                channel.connect(self.args.socket)
                with self.lock:
                    self.stats['ipc_connections'] += 1
                reader = threading.Thread(target=self.read_candidates, args=(channel, reader_stop))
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
                        channel.sendall((json.dumps(item, allow_nan=False) + '\n').encode('utf-8'))
            except (socket.error, ValueError):
                pass
            finally:
                reader_stop.set()
                channel.close()
                with self.lock:
                    self.stats['ipc_disconnects'] += 1
                    self.candidate_stopped = True
                self.publish_candidate(zero_candidate('runtime_disconnected', monotonic()))
            self.stop.wait(.5)

    def read_candidates(self, channel, reader_stop):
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
                if len(buffer) > MAX_CANDIDATE_BYTES:
                    raise ValueError('oversized_candidate_message')
                while b'\n' in buffer:
                    line, buffer = buffer.split(b'\n', 1)
                    envelope = json.loads(line.decode('utf-8'))
                    kind = envelope.get('type')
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
    parser.add_argument('--map-topic', default='/projected_map')
    parser.add_argument('--depth-topic', default='/camera/depth/image_rect_raw')
    parser.add_argument('--sensor-max-age', type=float, default=.36)
    parser.add_argument('--map-correction-max-age', type=float, default=8.)
    parser.add_argument('--seconds', type=float, default=0.)
    parser.add_argument('--report')
    parser.add_argument('--lock-file', default='/tmp/airace-p6-ingress.lock')
    args = parser.parse_args()
    if not finite(args.sensor_max_age) or args.sensor_max_age <= 0 or args.sensor_max_age > .5:
        raise ValueError('sensor_max_age must be in (0, .5] seconds')
    if args.map_correction_max_age <= 0 or not finite(args.map_correction_max_age):
        raise ValueError('map_correction_max_age must be finite and positive')
    process_lock = acquire_process_lock(args.lock_file)
    import rospy
    rospy.init_node('p6_onboard_ros_ingress', disable_signals=True)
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
