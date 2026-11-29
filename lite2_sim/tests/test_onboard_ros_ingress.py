"""Regressions for bounded IPC and fail-closed sensor/candidate adaptation."""
import base64
import importlib.util
from collections import deque
import threading
from pathlib import Path
from types import SimpleNamespace as Object

import pytest


SOURCE = Path(__file__).resolve().parents[1] / 'hardware/onboard_ros_ingress.py'
spec = importlib.util.spec_from_file_location('onboard_ros_ingress', SOURCE)
ingress = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ingress)


def test_latest_queue_bounds_map_flood_and_preserves_control_priority():
    queue = ingress.LatestSnapshots()
    for number in range(100):
        queue.put('map', {'number': number})
    queue.put('state', {'basic': 6})
    assert len(queue.pending) == 2
    assert queue.replaced == {'map': 99}
    assert queue.take() == {'basic': 6}
    assert queue.take() == {'number': 99}


def test_task_queue_preserves_order_and_prioritizes_cancel_over_sensor_flood():
    queue = ingress.LatestSnapshots()
    queue.put('map', {'data': {'number': 1}})
    queue.put('task', {'data': {'command': 'GOTO', 'task_id': 'a'}})
    queue.put('task', {'data': {'command': 'CANCEL', 'task_id': 'a'}})
    assert queue.take()['data']['command'] == 'GOTO'
    assert queue.take()['data']['command'] == 'CANCEL'


def test_detection_event_is_latest_only_and_never_blocks_task_channel():
    queue = ingress.LatestSnapshots()
    queue.put('detection', {'data': {'frame': 1}})
    queue.put('detection', {'data': {'frame': 2}})
    queue.put('task', {'data': {'command': 'PAUSE'}})
    assert queue.take()['data']['command'] == 'PAUSE'
    assert queue.take()['data']['frame'] == 2
    assert queue.replaced['detection'] == 1


def candidate(**changes):
    value = dict(linear_m_s=.2, angular_rad_s=.1, created_monotonic_s=10.,
                 valid_until_monotonic_s=10.2, shadow=True, motion_output_enabled=False)
    value.update(changes)
    return value


@pytest.mark.parametrize('changes,now', [
    ({'motion_output_enabled': True}, 10.1),
    ({'shadow': False}, 10.1),
    ({'linear_m_s': float('nan')}, 10.1),
    ({'valid_until_monotonic_s': 12.}, 10.1),
    ({'created_monotonic_s': 10.15}, 10.1),
    ({}, 10.21),
])
def test_candidate_rejects_authority_changes_and_bad_lifetime(changes, now):
    with pytest.raises(ValueError):
        ingress.validate_candidate(candidate(**changes), now)


def test_candidate_preserves_suggestion_as_shadow_diagnostic():
    result = ingress.validate_candidate(candidate(), 10.1)
    assert result['linear_m_s'] == .2
    assert result['motion_output_enabled'] is False
    assert result['candidate_ipc_latency_s'] == pytest.approx(.1)


def test_map_preserves_signed_occupancy_source_stamp_and_rotated_origin():
    orientation = Object(x=0., y=0., z=2**-.5, w=2**-.5)
    message = Object(header=Object(frame_id='map', stamp=Object(to_sec=lambda: 123.)),
                     info=Object(width=2, height=2, resolution=.05,
                                 origin=Object(position=Object(x=1., y=2.), orientation=orientation)),
                     data=[-1, 0, 49, 100])
    result = ingress.map_payload(message, 5., 123.15)
    assert base64.b64decode(result['data']) == bytes([255, 0, 49, 100])
    assert result['source_stamp_s'] == 123.
    assert result['received_monotonic_s'] == 5.
    assert result['age_s'] == pytest.approx(.15)
    assert result['origin']['yaw_deg'] == pytest.approx(90.)


def test_invalid_sensor_timestamp_is_rejected():
    for stamp in (0., float('nan'), float('inf')):
        with pytest.raises(ValueError):
            ingress.source_age(stamp, 100.)


def test_depth_glitches_never_extend_last_valid_exposure(monkeypatch):
    node = ingress.RosIngress.__new__(ingress.RosIngress)
    clock = Object(now=100.)
    monkeypatch.setattr(ingress, 'monotonic', lambda: clock.now)
    node.rospy = Object(Time=Object(now=lambda: Object(to_sec=lambda: clock.now)))
    node.lock = threading.RLock()
    node.args = Object(expected_depth_encodings=['16UC1'], expected_depth_frame=None)
    node.sensors = {}
    node.stats = {'depth_dropped_timing_frames': 0}
    node.last_depth_stamp = None

    def receive(stamp, data=b'12'):
        msg = Object(header=Object(stamp=Object(to_sec=lambda: stamp), frame_id='camera'),
                     width=1, height=1, step=2, data=data, encoding='16UC1')
        node.depth_received(msg)

    receive(99.)
    assert not node.sensors['depth']['valid']
    receive(99.9)
    good = node.sensors['depth'].copy()
    for stamp in (99., 99.85, 99.9, 99.9):
        clock.now += .11
        receive(stamp)
        assert node.sensors['depth'] == good
    assert clock.now - good['received_monotonic_s'] + good['age_s'] > .5
    assert node.stats['depth_dropped_timing_frames'] == 5
    receive(clock.now, data=b'')
    assert not node.sensors['depth']['valid']
    receive(99.9)
    assert not node.sensors['depth']['valid']
    receive(clock.now)
    assert node.sensors['depth']['valid']


def test_ros_shadow_topics_cannot_alias_sdk_velocity_topic():
    assert ingress.CANDIDATE_TOPIC == '/airace/onboard/candidate'
    assert ingress.STATUS_TOPIC == '/airace/onboard/ingress_status'
    assert 'rospy.Publisher("/airace/cmd_vel"' not in SOURCE.read_text(encoding='utf-8')


def test_input_loop_advances_each_sensor_age_with_its_stream_limit(monkeypatch):
    node = ingress.RosIngress.__new__(ingress.RosIngress)
    node.stop = Object(wait=Object())
    waits = iter([False, True])
    node.stop.wait = lambda timeout: next(waits)
    node.lock = threading.RLock()
    node.sensors = {
        'depth': dict(age_s=.1, received_monotonic_s=10., valid=True),
        'lidar': dict(age_s=.1, received_monotonic_s=10., valid=True),
    }
    node.candidate = dict(valid_until_monotonic_s=100.)
    node.candidate_stopped = True
    node.localization = lambda: pytest.fail("sensor freshness must not wait for TF")
    node.age_limit = lambda name, default: {'depth_max_age': .5,
                                            'lidar_max_age': .36}[name]
    queued = []
    node.enqueue = lambda kind, data: queued.append((kind, data))
    node.write_status = lambda: pytest.fail("sensor freshness must not wait for ROS diagnostics")
    monkeypatch.setattr(ingress, 'monotonic', lambda: 10.2)

    node.input_loop()

    assert queued and queued[0][0] == 'sensors'
    assert queued[0][1]['depth']['current_age_s'] == pytest.approx(.3)
    assert queued[0][1]['lidar']['current_age_s'] == pytest.approx(.3)


def test_obstacle_preflight_does_not_treat_execution_diagnostic_as_observation(monkeypatch):
    node = ingress.RosIngress.__new__(ingress.RosIngress)
    node.rospy = Object(get_published_topics=lambda: [])
    node.args = Object(map_topic='/projected_map',
                       depth_topic='/camera/aligned_depth_to_color/image_raw',
                       lidar_topic='/rslidar_points',
                       obstacle_topic='/airace/obstacles')
    node.preflight_started = 19.9
    node.preflight_timeout_s = 15.
    node.sensors = {}
    node.map_observed = False
    node.execution_observed = True
    node.map_metadata = None
    node.obstacle_metadata = dict(reason='not_evaluated', source_missing=None)
    monkeypatch.setattr(ingress, 'monotonic', lambda: 20.)

    node.update_preflight()

    assert node.preflight['topics']['obstacle']['state'] == 'publisher_missing'
    assert node.preflight['topics']['obstacle']['observed'] is True


@pytest.mark.parametrize(("age", "lookup_fails"), [(0.15, False), (0.45, False), (0.61, False), (0.45, True)])
def test_localization_uses_cloud_stamp_with_its_own_deadline(monkeypatch, age, lookup_fails):
    node = ingress.RosIngress.__new__(ingress.RosIngress)
    node.lock = threading.RLock()
    node.args = Object(sensor_max_age=.36, map_correction_max_age=8.)
    node.rospy = Object(Time=Object(now=lambda: Object(to_sec=lambda: 123. + age)))
    node.last_processed_cloud = None
    node.last_localization = None
    node.map_correction = None
    node.stats = {'matched_clouds': 0, 'tf_rejections': 0}
    node.timing_samples = deque()
    stamp = Object(to_sec=lambda: 123., to_nsec=lambda: 123000000000)
    stale_stamp = Object(to_sec=lambda: 122., to_nsec=lambda: 122000000000)
    node.pending_clouds = [(stale_stamp, 'rslidar', {'age_s': .1}),
                           (stamp, 'rslidar', {'received_monotonic_s': 10.1, 'age_s': .1})]
    node.tf = Object(transformations=Object(euler_from_quaternion=lambda rotation: (0, 0, 0)))
    node.tf.Exception = node.tf.LookupException = node.tf.ConnectivityException = node.tf.ExtrapolationException = RuntimeError
    lookups = []

    def lookup(target, source, requested_stamp):
        lookups.append((target, source, requested_stamp))
        if lookup_fails:
            raise RuntimeError("odom transform has not reached the cloud timestamp")
        return [1., 2., 0.], [0., 0., 0., 1.]

    node.transforms = Object(lookupTransform=lookup)
    messages = []
    node.enqueue = lambda kind, data: messages.append((kind, data))
    monkeypatch.setattr(ingress, 'monotonic', lambda: 10. + age)
    node.localization()
    if age > ingress.LOCALIZATION_MAX_AGE_S:
        assert not lookups
        assert messages[0][1]['exact_tf'] is False
        assert messages[0][1]['detail'] == 'stale_or_future_lidar'
        return
    if lookup_fails:
        assert messages[0][1]['detail'] == 'odom transform has not reached the cloud timestamp'
        assert messages[0][1]['valid'] is False
        return
    assert len(lookups) == 3
    assert all(requested is stamp for _, _, requested in lookups)
    assert messages[0][0] == 'localization'
    result = messages[0][1]
    assert result['exact_tf'] is True
    assert result['map_correction_valid'] is False
    assert result['pose_monotonic_s'] == pytest.approx(10.)
    assert result['age_s'] == pytest.approx(age)


def test_graph_activity_keeps_a_fresh_accepted_correction_valid_while_stationary():
    node = ingress.RosIngress.__new__(ingress.RosIngress)
    node.lock = threading.RLock()
    node.args = Object(map_correction_max_age=8., sensor_max_age=.36)
    node.map_correction = dict(age_s=.1, received_monotonic_s=10., source_stamp_s=123.,
                               accepted_at_receipt=True)
    node.graph_activity_received_monotonic_s = 30.
    node.rospy = Object(Time=Object(now=lambda: Object(to_sec=lambda: 143.3)))

    result = node.correction_health(30.2)

    assert result['map_correction_valid'] is True
    assert result['map_correction_age_s'] == pytest.approx(20.3)
    assert result['graph_activity_age_s'] == pytest.approx(.2)


def test_graph_activity_is_diagnostic_only_and_never_blocks_localization():
    """Mapper input activity must not gate pose validity (2026-11-22 decision).

    hdl_graph_slam publishes read_until on keyframes; a stationary robot can go
    silent. The old code put graph_active into map_correction_valid, which
    invalidated localization and locked motion.
    """
    node = ingress.RosIngress.__new__(ingress.RosIngress)
    node.lock = threading.RLock()
    node.args = Object(map_correction_max_age=8., sensor_max_age=.36,
                       graph_activity_max_age=2., graph_activity_warn_age=10.)
    node.map_correction = dict(age_s=7.9, received_monotonic_s=10., source_stamp_s=123.,
                               accepted_at_receipt=True)
    node.graph_activity_received_monotonic_s = 30.
    ros_now = [153.4]
    node.rospy = Object(Time=Object(now=lambda: Object(to_sec=lambda: ros_now[0])))
    result = node.correction_health(32.5)   # graph age 2.5 s > 2.0 s window
    assert result['map_correction_valid'] is True
    assert result['graph_active'] is False
    assert result['graph_health'] == 'idle'
    ros_now[0] += 12.5   # keep the ROS clock advancing with monotonic
    result = node.correction_health(45.0)   # graph age 15 s > 10 s warn
    assert result['map_correction_valid'] is True
    assert result['graph_health'] == 'stale'

    node.map_correction['accepted_at_receipt'] = False
    node.graph_activity_received_monotonic_s = 30.3
    result = node.correction_health(30.4)
    assert result['map_correction_valid'] is False
    assert result['map_correction_reason'] == 'original_graph_correction_invalid_at_receipt'


def test_graph_activity_accepts_self_filtered_frame_id():
    """Field measurement 2026-11-22: read_until frame_id is self_filtered."""
    node = ingress.RosIngress.__new__(ingress.RosIngress)
    node.lock = threading.RLock()
    node.graph_activity_received_monotonic_s = None
    node.graph_activity_received(Object(frame_id='/rslidar_points_self_filtered'))
    assert node.graph_activity_received_monotonic_s is not None
    node.graph_activity_received_monotonic_s = None
    node.graph_activity_received(Object(frame_id='/unrelated'))
    assert node.graph_activity_received_monotonic_s is None


def test_map_correction_current_age_is_diagnostic_only():
    """User decision A (2026-11-22): current correction age is a diagnostic,
    not a validity input; a stationary robot keeps a valid pose."""
    node = ingress.RosIngress.__new__(ingress.RosIngress)
    node.lock = threading.RLock()
    node.args = Object(map_correction_max_age=8.)
    node.map_correction = dict(age_s=1.0, received_monotonic_s=10., source_stamp_s=100.,
                               accepted_at_receipt=True)
    node.graph_activity_received_monotonic_s = None
    ros_now = [101.5]
    node.rospy = Object(Time=Object(now=lambda: Object(to_sec=lambda: ros_now[0])))
    result = node.correction_health(10.5)
    assert result['map_correction_currently_fresh'] is True
    assert result['map_correction_valid'] is True
    ros_now[0] += 9.5
    result = node.correction_health(20.0)   # correction age 11 s > 8 s
    assert result['map_correction_currently_fresh'] is False
    assert result['map_correction_valid'] is True
    assert result['map_correction_current_max_age_s'] == pytest.approx(8.0)


def test_graph_correction_expires_across_ros_clock_jump():
    node = ingress.RosIngress.__new__(ingress.RosIngress)
    node.lock = threading.RLock()
    node.args = Object(sensor_max_age=.36)
    node.map_correction = dict(age_s=.1, received_monotonic_s=10., source_stamp_s=123.,
                               accepted_at_receipt=True)
    node.graph_activity_received_monotonic_s = 30.
    ros_now = [1795009330.]
    node.rospy = Object(Time=Object(now=lambda: Object(to_sec=lambda: ros_now[0])))
    assert node.correction_health(30.2)['map_correction_reason'] == 'graph_correction_precedes_ros_clock_jump'
    ros_now[0] = 143.4
    assert not node.correction_health(30.3)['map_correction_valid']
    node.map_correction = dict(age_s=.1, received_monotonic_s=30.3, source_stamp_s=143.3,
                               accepted_at_receipt=True)
    assert node.correction_health(30.3)['map_correction_valid']
