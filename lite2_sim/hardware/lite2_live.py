"""ROS1 RGB-D and vendor-state deployment, with a bounded straight-line trial.

Run bridge first, inspect preflight, then run mission on the perception host.
Vendor packet layouts follow Lite2 software interface V1.2.3.
"""
import argparse
import json
import math
import os
from pathlib import Path
import socket
import struct
import sys
import threading
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers" / "sensor_capture"))
sys.path.append("/opt/ros/melodic/lib/python2.7/dist-packages")
import subprocess

import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String, Float64
from std_srvs.srv import Trigger, TriggerResponse
from navigation_core.contracts import NavigationObservation
from navigation_core.control import NavigationController
from navigation_core.planner import PlanResult
from vendor_protocol import decode_state, decode_command, velocity_packets
from bridge_runtime import (ControlOwnerStore, OnboardCommandLease,
                            OnboardControlServer, OnboardStopFeedback, open_bridge_sockets)
from execution_guard import (DEPTH_TIMEOUT_S, fresh, guarded_velocity, limit_acceleration,
                             MAX_FORWARD_ACCEL_M_S2, MAX_FORWARD_M_S, MAX_REVERSE_M_S,
                             MAX_YAW_ACCEL_RAD_S2, MAX_YAW_RAD_S,
                             ONBOARD_MAX_FORWARD_M_S, ONBOARD_MAX_REVERSE_M_S,
                             ONBOARD_MAX_YAW_RAD_S, onboard_depth_time)
from obstacle_guard import guard_velocity as obstacle_guard_velocity, decode_observation
try:
    from perception_config import load as load_perception_config
except ImportError:
    from lite2_sim.hardware.perception_config import load as load_perception_config

#: 部署开关：代码默认保持失败关闭；现场由 run_bridge_service.sh 设置
#: AIRACE_OBSTACLE_GATE=0 临时关闭障碍门禁，需要时改回 1 并重启桥接。
OBSTACLE_GATE_ENABLED = os.environ.get("AIRACE_OBSTACLE_GATE", "1") != "0"

# Standing leg-odometry jitter on Lite2 measures ~0.03 m/s lateral while the
# robot is stationary; the original 0.02 m/s acquire bound could never pass on
# hardware. Bounds stay well below walking speed and are env-tunable.
ACQUIRE_MAX_LINEAR_M_S = float(os.environ.get("AIRACE_ACQUIRE_MAX_LINEAR_M_S", "0.08"))
ACQUIRE_MAX_YAW_RAD_S = float(os.environ.get("AIRACE_ACQUIRE_MAX_YAW_RAD_S", "0.05"))
ACQUIRE_MAX_GOAL_M_S = float(os.environ.get("AIRACE_ACQUIRE_MAX_GOAL_M_S", "0.02"))

# Vendor firmware latches protection (basic 8/9/11) after an estop packet; a
# software reset alone cannot clear it. The documented recovery is restarting
# jy_exe.service on the motion host while this bridge keeps its heartbeat.
MOTION_HOST = os.environ.get("AIRACE_MOTION_HOST", "192.168.1.120")
MOTION_HOST_USER = os.environ.get("AIRACE_MOTION_HOST_USER", "ysc")
MOTION_RECOVERY_ENABLED = os.environ.get("AIRACE_MOTION_RECOVERY", "1") != "0"
PROTECTION_BASICS = (8, 9, 11)

TRIAL_SETTINGS = dict(command_timeout_s=0.2, navigation_timeout_s=20.0,
                      observation_timeout_s=0.5, goal_tolerance_m=0.025,
                      front_stop_angle_rad=0.8, front_stop_distance_m=0.65,
                      max_linear_speed_m_s=0.05, max_yaw_speed_rad_s=0.1,
                      stuck_timeout_s=4.0, progress_distance_m=0.025,
                      lookahead_m=0.15)

#: 机载控制会话心跳周期（厂商要求 >1 Hz，这里 5 Hz）
CONTROL_HEARTBEAT_PERIOD_S = 0.2
#: 姿态确认超时
POSTURE_TIMEOUT_S = 20.0
#: 进入控制会话后等待心跳生效的时间（让运动主机完成终端登记）
CONTROL_SESSION_SETTLE_S = 0.3
#: 姿态请求的心跳预热时间，计入整个姿态操作的超时预算。
POSTURE_SETTLE_S = 3.0


def emit(event, **values):
    values.update(event=event)
    print(json.dumps(values, allow_nan=False), flush=True)


def bridge(control_socket_path=None):
    # Own the receive socket before registering the fixed ROS node name.
    # A duplicate startup must fail before ROS can shut down the existing node.
    receiver, sender = open_bridge_sockets()
    owner_store = ControlOwnerStore()
    onboard_lease = OnboardCommandLease() if control_socket_path else None
    stop_feedback = OnboardStopFeedback()
    emit("vendor_source_port", port=sender.getsockname()[1])
    lock = threading.RLock()
    # ROS services run on separate threads. Safety cancellation must not wait for
    # a posture/prepare request, while ordinary control actions remain exclusive.
    operation_lock = threading.Lock()
    command = [0.0, 0.0, 0.0]
    #: True while the last onboard velocity frame is a keepalive zero (a lease
    #: refresh, not an operator stop).  The acceleration state must survive it:
    #: otherwise every slow control tick restarts the slew from zero and the
    #: bridge under-delivers the host's yaw command.
    command_keepalive = [False]
    #: 每条 velocity 命令携带的加速度上限（UI → host limits → transport → 桥）。
    #: None = 旧 host 没带该字段 → 回落硬常量，绝不再读标定文件的 accel 字段。
    command_accel = [None, None]
    accel_warned = [False]
    last_onboard_output = [0.0, 0.0, 0.0]
    state = {"received": 0.0, "basic": 0}
    last_basic = [None]
    feedback = {"joystick": [0.0, 0.0, 0.0], "goal_velocity": [0.0, 0.0, 0.0],
                "command_received": 0.0}
    control = dict(armed=False, mode_confirmed=False, depth_time=0.0,
                   automatic_ack=0.0, requested_at=0.0)
    #: 待命/未使能期间也持续心跳；仅明确释放、急停、遥控接管或退出停止。
    session = dict(active=False, heartbeat_sent=0, started_at=0.0,
                   last_heartbeat=0.0, paused_reason="", generation=0)
    # rospy.is_shutdown() is not a reliable pre-init gate; keep UDP heartbeat
    # alive until ROS is ready, then honor rospy shutdown / bridge_stop.
    ros_ready = [False]
    bridge_stop = threading.Event()
    velocity_limits = dict(max_forward_m_s=MAX_FORWARD_M_S,
                           max_reverse_m_s=MAX_REVERSE_M_S,
                           max_yaw_rad_s=MAX_YAW_RAD_S)
    if os.environ.get("AIRACE_DEBUG_PROFILE", "") == "first_motion":
        velocity_limits = dict(max_forward_m_s=1.0, max_reverse_m_s=0.5,
                               max_yaw_rad_s=0.5)
    obstacles = dict(observation=None, last_source_time=None, error="no_observation")
    motion_recovery = dict(state="idle", message="", started_at=0.0, finished_at=0.0)
    obstacle_calibration = dict(calibrated=False)

    def send(v, w):
        for packet in velocity_packets(v, w):
            sender.sendto(packet, ("192.168.1.120", 43893))

    def mode_packet(code):
        sender.sendto(struct.pack("<3i", code, 0, 0), ("192.168.1.120", 43893))

    def start_session(reason=""):
        """建立/恢复机载控制会话（单一心跳源）。"""
        with lock:
            if session["paused_reason"] in ("release", "estop", "remote_takeover"):
                raise RuntimeError("Explicit /airace/claim required after %s" % session["paused_reason"])
            resumed = not session["active"]
            if resumed:
                # Send immediately: a newly connected controller must not wait
                # for the heartbeat thread's next scheduling slot.
                mode_packet(0x21040001)
                session.update(active=True, heartbeat_sent=0,
                               started_at=time.monotonic(),
                               last_heartbeat=time.monotonic(), paused_reason="",
                               generation=session["generation"] + 1)
                session["heartbeat_sent"] = 1
            generation = session["generation"]
        if resumed:
            emit("control_session", active=True, reason=reason)
        return generation

    def cancel_operations():
        """Invalidate sleeping workers without releasing the standby heartbeat."""
        with lock:
            session["generation"] += 1
            control.update(armed=False, mode_confirmed=False,
                           automatic_ack=0.0, requested_at=0.0, input_hold_since=None)
            command[:] = [0.0, 0.0, 0.0]
            command_keepalive[0] = False
            last_onboard_output[:] = [0.0, 0.0, 0.0]

    def operation_current(generation):
        return (session["active"] and session["generation"] == generation
                and not rospy.is_shutdown())

    def stop_session(reason=""):
        with lock:
            cancel_operations()
            if onboard_lease is not None:
                onboard_lease.revoke()
            was_active = session["active"]
            # A stream's normal cleanup must not erase a takeover/estop latch
            # and let its automatic reconnect silently acquire control again.
            if session["paused_reason"] in ("estop", "remote_takeover"):
                reason = session["paused_reason"]
            session.update(active=False, paused_reason=reason)
            control["stream_attached"] = False
            if reason in ("release", "estop", "remote_takeover"):
                owner_store.save(reason)
        if was_active:
            emit("control_session", active=False, reason=reason)

    def heartbeat_loop():
        """持续发送 0x21040001；可在 ROS 初始化前运行，姿态待命期间不中断。"""
        while not bridge_stop.is_set():
            if ros_ready[0] and rospy.is_shutdown():
                break
            try:
                with lock:
                    if session["active"]:
                        mode_packet(0x21040001)
                        session["heartbeat_sent"] += 1
                        session["last_heartbeat"] = time.monotonic()
            except Exception as error:
                emit("heartbeat_error", error=str(error))
            time.sleep(CONTROL_HEARTBEAT_PERIOD_S)

    def acquire_service(_request):
        """Acquire standby heartbeats only; never arm or issue a posture toggle."""
        if onboard_lease is not None:
            return TriggerResponse(success=False, message="Bridge is in exclusive onboard mode")
        with lock:
            if session["paused_reason"] in ("release", "estop", "remote_takeover"):
                return TriggerResponse(success=False,
                                       message="Control acquisition refused: %s; explicit operator recovery required"
                                               % session["paused_reason"])
            # A replacement stream can arrive after its predecessor was killed
            # without cleanup. Never inherit its armed state or pending action.
            cancel_operations()
            control.update(stream_attached=True, stream_received=time.monotonic())
            send(0.0, 0.0)
            if session["active"]:
                return TriggerResponse(success=True,
                                       message="Standby heartbeat continues; previous motion disarmed")
            start_session("control_connection")
        return TriggerResponse(success=True,
                               message="Standby heartbeat started; motion remains disarmed")

    def daemon_standby():
        """Start independently of SSH/UI; a persisted explicit handoff stays released."""
        with lock:
            mode = owner_store.load()
            cancel_operations()
            if mode != "host":
                session.update(active=False, paused_reason=mode)
                emit("control_session", active=False, reason="persisted_%s" % mode)
                return
            send(0.0, 0.0)
            start_session("daemon_start")

    def detach_service(_request):
        """A UI/SSH exit cancels motion without relinquishing the daemon's heartbeat."""
        if onboard_lease is not None:
            return TriggerResponse(success=False, message="Bridge is in exclusive onboard mode")
        with lock:
            cancel_operations()
            control["stream_attached"] = False
            if session["active"]:
                send(0.0, 0.0)
                mode_packet(0x21010C02)
        return TriggerResponse(success=True,
                               message="Motion disarmed; daemon standby heartbeat unchanged")

    def claim_service(_request):
        """Explicit operator recovery only; never called by automatic reconnect."""
        if onboard_lease is not None:
            return TriggerResponse(success=False, message="Restore the Host bridge before claiming Host control")
        with lock:
            now = time.monotonic()
            if not fresh(state.get("received"), now, 0.3) or state.get("basic") not in (1, 6):
                return TriggerResponse(success=False, message="Claim refused: require fresh normal lying/standing state")
            if (not fresh(feedback.get("command_received"), now, 0.3)
                    or max(abs(value) for value in feedback.get("joystick", [0.0])) >= 0.03):
                return TriggerResponse(success=False, message="Claim refused: remote state stale or joystick active")
            cancel_operations()
            control["stream_attached"] = False
            owner_store.save("release" if onboard_lease is not None else "host")
            session["paused_reason"] = ""
            send(0.0, 0.0)
            start_session("explicit_claim")
        return TriggerResponse(success=True, message="Host standby claimed; motion remains disarmed")

    def reset_estop_service(_request):
        """Explicitly restore standby after estop, including latched protection."""
        # Only an ACTIVE onboard lease blocks the onsite recovery path; the lease
        # object itself always exists when the control socket is configured.
        if onboard_lease is not None and onboard_lease.token is not None:
            return TriggerResponse(success=False, message="Onboard emergency stop requires onsite recovery")
        with lock:
            now = time.monotonic()
            if session["paused_reason"] not in ("", "estop", "release"):
                return TriggerResponse(success=False, message="Reset refused: control handed off to another operator")
            if not fresh(state.get("received"), now, 0.3):
                return TriggerResponse(success=False, message="Reset refused: stale robot state")
            if state.get("basic") not in (1, 6, 8, 9):
                return TriggerResponse(success=False, message="Reset refused: robot posture requires onsite recovery")
            if (not fresh(feedback.get("command_received"), now, 0.3)
                    or max(abs(value) for value in feedback.get("joystick", [0.0])) >= 0.03):
                return TriggerResponse(success=False, message="Reset refused: remote state stale or joystick active")
            cancel_operations()
            owner_store.save("release" if onboard_lease is not None else "host")
            session["paused_reason"] = ""
            start_session("explicit_estop_reset")
            control.update(stream_attached=True, stream_received=now)
            send(0.0, 0.0)
        return TriggerResponse(success=True, message="Standby restored; motion remains disarmed")

    def posture_service(target_basic, label):
        """站立/趴下服务：由单一控制会话发心跳 + 单次 0x21010202，轮询 basic。"""

        def handler(_request):
            if onboard_lease is not None and onboard_lease.token is not None:
                return TriggerResponse(success=False, message="Onboard mode requires onsite posture control")
            if not operation_lock.acquire(False):
                return TriggerResponse(success=False, message="Another control action is in progress")
            try:
                return run_posture()
            finally:
                operation_lock.release()

        def run_posture():
            deadline = time.monotonic() + POSTURE_TIMEOUT_S
            with lock:
                if session["paused_reason"] in ("release", "estop", "remote_takeover"):
                    return TriggerResponse(success=False, message="Posture refused: explicit control claim required")
                current = state.get("basic")
                state_time = state.get("received")
                if not fresh(state_time, time.monotonic(), 0.3):
                    return TriggerResponse(success=False, message="Posture refused: stale robot state")
                if current not in (1, 6):
                    return TriggerResponse(
                        success=False,
                        message="Robot basic=%s, refuse posture change to %s" % (current, label))
                cancel_operations()
                send(0.0, 0.0)
                generation = start_session("posture_%s" % label)
                if current == target_basic:
                    return TriggerResponse(
                        success=True, message="Robot already %s (basic=%s)" % (label, current))
            time.sleep(POSTURE_SETTLE_S)
            with lock:
                current = state.get("basic")
                state_time = state.get("received")
                if not operation_current(generation) or not fresh(state_time, time.monotonic(), 0.3):
                    return TriggerResponse(success=False,
                                           message="Posture cancelled: session changed or state stale")
                if current == target_basic:
                    return TriggerResponse(success=True,
                                           message="%s confirmed (basic=%s)" % (label, current))
                if current not in (1, 6):
                    return TriggerResponse(success=False,
                                           message="Posture refused: basic changed to %s" % current)
                # Generation check and toggle are atomic with safety cancellation.
                # Every request sends this toggle at most once.
                mode_packet(0x21010202)
            while time.monotonic() < deadline and not rospy.is_shutdown():
                with lock:
                    current = state.get("basic")
                    state_time = state.get("received")
                    if not operation_current(generation) or not fresh(state_time, time.monotonic(), 0.3):
                        return TriggerResponse(success=False,
                                               message="Posture cancelled: session changed or state stale")
                    if current == target_basic:
                        return TriggerResponse(
                            success=True,
                            message="%s confirmed (basic=%s), heartbeat continues" % (label, current))
                if current in (8, 9, 11):
                    return TriggerResponse(
                        success=False,
                        message="Robot entered protection state basic=%s "
                                "during %s; stop and recover manually"
                                % (current, label))
                time.sleep(0.05)
            with lock:
                current = state.get("basic")
            if target_basic == 6 and current == 1:
                return TriggerResponse(
                    success=False,
                    message="站立指令未被执行，机器人仍正常趴下(basic=1)。"
                            "可能被手机或旧终端占用控制权；请退出手机App并检查控制终端登记。"
                            "待命心跳继续，未重复发送站趴指令。")
            return TriggerResponse(
                success=False,
                message="Posture timeout: expected basic=%s, current basic=%s"
                        % (target_basic, current))

        return handler

    def estop_service(_request):
        with lock:
            try:
                # The emergency packet must not wait on persistent storage.
                send(0.0, 0.0)
                mode_packet(0x21010C0E)
            finally:
                stop_session("estop")
        for _ in range(2):
            time.sleep(0.02)
            with lock:
                mode_packet(0x21010C0E)
        return TriggerResponse(success=True,
                               message="Vendor estop 0x21010C0E sent x3")

    def release_service(_request):
        """安全释放控制会话：零速 + 手动模式，不发送站立/姿态指令。"""
        with lock:
            try:
                send(0.0, 0.0)
                mode_packet(0x21010C02)  # 手动模式：交还控制权
            finally:
                stop_session("release")
        return TriggerResponse(
            success=True,
            message="Manual mode requested; control session released (no posture command)")

    def prepare(_):
        if onboard_lease is not None:
            return TriggerResponse(success=False, message="Prepare requires the local onboard lease")
        if not operation_lock.acquire(False):
            return TriggerResponse(success=False, message="Another control action is in progress")
        try:
            return run_prepare()
        finally:
            operation_lock.release()

    def run_prepare(expected_token=None):
        with lock:
            if onboard_lease is not None and (
                    expected_token != onboard_lease.token
                    or not onboard_lease.valid(time.monotonic())):
                return TriggerResponse(success=False, message="Onboard lease expired")
            if session["paused_reason"] in ("release", "estop", "remote_takeover"):
                return TriggerResponse(success=False, message="Prepare refused: explicit control claim required")
            cancel_operations()
            generation = start_session("prepare")
        time.sleep(CONTROL_SESSION_SETTLE_S)
        with lock:
            if not operation_current(generation):
                return TriggerResponse(success=False, message="Prepare cancelled: control session changed")
            now = time.monotonic()
            if onboard_lease is not None and (
                    not onboard_lease.valid(now) or not onboard_ready(now)):
                return TriggerResponse(success=False, message="Onboard lease or safety inputs expired")
            # Only a newly received ACK for this request can enable motion.
            control.update(automatic_ack=0.0, requested_at=now)
            send(0.0, 0.0)
            mode_packet(0x21010D06)
            mode_packet(0x21010C03)
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and not rospy.is_shutdown():
            with lock:
                if not operation_current(generation):
                    return TriggerResponse(success=False, message="Prepare cancelled: control session changed")
                if onboard_lease is not None and not onboard_lease.valid(time.monotonic()):
                    return TriggerResponse(success=False, message="Onboard lease expired")
                confirmed = (control["automatic_ack"] > 0.0
                             and control["automatic_ack"] >= control["requested_at"])
                if confirmed and (onboard_lease is None or onboard_ready(time.monotonic())):
                    control.update(armed=True, mode_confirmed=True)
                    if onboard_lease is not None:
                        command[:] = [0.0, 0.0, time.monotonic()]
                        command_keepalive[0] = False
                    return TriggerResponse(success=True, message="Automatic-mode acknowledgement received")
            time.sleep(0.02)
        with lock:
            if operation_current(generation):
                control.update(armed=False, mode_confirmed=False)
                send(0.0, 0.0)
                mode_packet(0x21010C02)
        return TriggerResponse(success=False, message="No automatic-mode acknowledgement in 3 seconds")

    def disarm(_):
        with lock:
            cancel_operations()
            if onboard_lease is not None:
                onboard_lease.revoke()
            if session["active"]:
                send(0.0, 0.0)
                mode_packet(0x21010C02)
                mode_packet(0x21010D05)
        return TriggerResponse(success=True,
                               message="Zero velocity sent and manual standing requested; standby heartbeat unchanged")

    # Close the firmware communication window before ROS master/network ready.
    if onboard_lease is None:
        daemon_standby()
    else:
        # The onboard bridge must keep the 5 Hz standby heartbeat alive from
        # boot; otherwise the motion host latches protection after ~60 s without
        # communication and the first stand request triggers 1->8->9. Keep the
        # persisted motion latch (estop / remote_takeover) without blocking the
        # heartbeat: motion stays gated, the host console can still reset/claim.
        try:
            owner_mode = owner_store.load()
        except Exception:
            owner_mode = "remote_takeover"
        if owner_mode not in ("release", "host", "estop", "remote_takeover"):
            owner_mode = "remote_takeover"
        session["paused_reason"] = (owner_mode if owner_mode in ("estop", "remote_takeover")
                                    else "release")
        with lock:
            if not session["active"]:
                mode_packet(0x21040001)
                session.update(active=True, heartbeat_sent=1,
                               started_at=time.monotonic(),
                               last_heartbeat=time.monotonic(),
                               generation=session["generation"] + 1)
                emit("control_session", active=True, reason="onboard_boot_standby")
    heartbeat_thread = threading.Thread(target=heartbeat_loop)
    heartbeat_thread.daemon = True
    heartbeat_thread.start()

    rospy.init_node("airace_vendor_bridge")
    ros_ready[0] = True
    velocity_limits.update(rospy.get_param("~velocity_limits", velocity_limits))
    obstacle_calibration = rospy.get_param("~obstacle_calibration", dict(calibrated=False))
    state_pub = rospy.Publisher("/airace/state", String, queue_size=2)
    raw_pub = rospy.Publisher("/airace/raw_packet", String, queue_size=128)
    diagnostic_pub = rospy.Publisher("/airace/execution", String, queue_size=10)

    def velocity(msg):
        with lock:
            if onboard_lease is not None:
                return
            command[:] = [msg.linear.x, msg.angular.z, time.monotonic()]
            command_keepalive[0] = False
            if control.get("stream_attached"):
                control["stream_received"] = command[2]

    if onboard_lease is None:
        rospy.Subscriber("/airace/cmd_vel", Twist, velocity, queue_size=1)

    def depth_heartbeat(message):
        with lock:
            control["depth_time"] = message.data

    # The onboard service is launched outside a roslaunch namespace.  Keep the
    # private parameter authoritative when present, but allow the systemd unit
    # to provide the deployed camera topic through the environment so startup
    # does not depend on a separate rosparam race.
    depth_topic = rospy.get_param(
        "~onboard_depth_topic",
        os.environ.get("AIRACE_ONBOARD_DEPTH_TOPIC",
                       load_perception_config().get(
                           "depth_topic", "/camera/aligned_depth_to_color/image_raw")),
    )
    obstacle_topic = rospy.get_param(
        "~obstacle_topic",
        os.environ.get("AIRACE_OBSTACLE_TOPIC",
                       load_perception_config().get("obstacle_topic", "/airace/obstacles")),
    )
    depth_input = {"last_stamp": None}

    def onboard_depth_received(message):
        with lock:
            try:
                depth_input["last_stamp"], control["depth_time"] = onboard_depth_time(
                    message, rospy.Time.now().to_sec(), time.monotonic(), depth_input["last_stamp"])
            except (ValueError, TypeError, AttributeError):
                control["depth_time"] = 0.0

    if depth_topic:
        rospy.Subscriber(depth_topic, Image, onboard_depth_received, queue_size=1)
    else:
        rospy.Subscriber("/airace/depth_received", Float64, depth_heartbeat, queue_size=1)

    def obstacles_received(message):
        # Same-host CLOCK_MONOTONIC event times and base_link only. Malformed,
        # replayed or producer-invalid messages must not preserve a prior clear.
        with lock:
            try:
                observation = decode_observation(message.data, time.monotonic(),
                                                 obstacles["last_source_time"])
            except (TypeError, ValueError, OverflowError) as error:
                obstacles.update(observation=None, error=str(error))
            else:
                obstacles.update(observation=observation, error="",
                                 last_source_time=observation["received"])

    rospy.Subscriber(obstacle_topic, String, obstacles_received, queue_size=1)
    rospy.Service("/airace/acquire", Trigger, acquire_service)
    rospy.Service("/airace/prepare", Trigger, prepare)
    rospy.Service("/airace/disarm", Trigger, disarm)
    rospy.Service("/airace/stand", Trigger, posture_service(6, "standing"))
    rospy.Service("/airace/lie", Trigger, posture_service(1, "lying"))
    rospy.Service("/airace/estop", Trigger, estop_service)
    rospy.Service("/airace/reset_estop", Trigger, reset_estop_service)
    rospy.Service("/airace/release", Trigger, release_service)
    rospy.Service("/airace/detach", Trigger, detach_service)
    rospy.Service("/airace/claim", Trigger, claim_service)

    def stop_onboard_lease(reason):
        stop_id = None
        with lock:
            had_lease = onboard_lease.token is not None
            if had_lease:
                control["last_lease_release"] = reason
            onboard_lease.revoke()
            cancel_operations()
            if session["active"]:
                send(0.0, 0.0)
                stop_id = stop_feedback.sent(time.monotonic())
                mode_packet(0x21010C02)
            if had_lease:
                emit("onboard_lease_released", reason=reason, monotonic_s=time.monotonic(),
                     basic=state.get("basic"))
        return stop_id

    def onboard_input_fault(now):
        if state.get("basic") != 6:
            return "motion_mode_not_ready"
        if state.get("error_state"):
            return "vendor_error"
        if not fresh(state.get("received"), now, 0.3):
            return "stale_state"
        if not fresh(feedback.get("command_received"), now, 0.3):
            return "stale_command_feedback"
        if max(abs(value) for value in feedback.get("joystick", [1])) >= 0.03:
            return "remote_takeover"
        if not fresh(control["depth_time"], now, DEPTH_TIMEOUT_S):
            return "stale_depth"
        return ""

    def onboard_ready(now):
        return not onboard_input_fault(now)

    def onboard_lease_fault(now):
        if onboard_lease.token is None:
            return "onboard_control_unavailable"
        if not onboard_lease.valid(now):
            stop_onboard_lease("lease_expired")
            return "onboard_control_unavailable"
        fault = onboard_input_fault(now)
        if not fault:
            control["input_hold_since"] = None
            return ""
        if fault in ("stale_state", "stale_command_feedback", "stale_depth"):
            started = control.get("input_hold_since")
            if started is None:
                control["input_hold_since"] = now
                command[:] = [0.0, 0.0, now]
                command_keepalive[0] = False
                send(0.0, 0.0)
                started = now
            if now - started < 0.5:
                return fault
        stop_onboard_lease(fault)
        return "onboard_control_unavailable"

    def onboard_prepare(token):
        try:
            outcome = run_prepare(token)
            if not outcome.success:
                with lock:
                    if onboard_lease.token == token:
                        stop_onboard_lease("prepare_failed")
        except Exception as error:
            with lock:
                if onboard_lease.token == token:
                    stop_onboard_lease("prepare_exception")
            emit("onboard_prepare_failure", error=str(error))
        finally:
            operation_lock.release()

    def onboard_claim(now):
        """Console-side claim for posture only; keeps Host ROS claim exclusive."""
        if not fresh(state.get("received"), now, 0.3) or state.get("basic") not in (1, 6):
            return False, "Claim refused: require fresh normal lying/standing state"
        if (not fresh(feedback.get("command_received"), now, 0.3)
                or max(abs(value) for value in feedback.get("joystick", [0.0])) >= 0.03):
            return False, "Claim refused: remote state stale or joystick active"
        cancel_operations()
        control["stream_attached"] = False
        owner_store.save("release")
        session["paused_reason"] = ""
        send(0.0, 0.0)
        start_session("onboard_console_claim")
        return True, ""

    def recovery_gate(now):
        """Only recover a latched, disarmed, stationary robot."""
        if not MOTION_RECOVERY_ENABLED:
            return False, "recovery_disabled"
        if onboard_lease is not None and onboard_lease.token is not None:
            return False, "lease_active"
        if control["armed"]:
            return False, "armed"
        if motion_recovery["state"] == "running":
            return False, "already_running"
        if not fresh(state.get("received"), now, 0.5):
            return False, "stale_state"
        if state.get("basic") not in PROTECTION_BASICS:
            return False, "not_in_protection"
        rpy = state.get("rpy_deg") or [0.0, 0.0, 0.0]
        if max(abs(rpy[0]), abs(rpy[1])) > 15.0:
            return False, "tilt_unsafe"
        return True, ""

    def run_motion_recovery():
        command = ["ssh", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=accept-new",
                   "-o", "ConnectTimeout=6", f"{MOTION_HOST_USER}@{MOTION_HOST}",
                   "sudo -n /bin/systemctl restart jy_exe.service"]
        ok = False
        message = ""
        try:
            # Python 3.6 on the perception host: capture_output/text are 3.7+.
            result = subprocess.run(command, stdout=subprocess.PIPE,
                                    stderr=subprocess.PIPE, timeout=60)
            if result.returncode != 0:
                detail = result.stderr.decode("utf-8", "replace").strip()[:200]
                message = f"运动主机重启失败：{detail or result.returncode}"
            else:
                deadline = time.monotonic() + 60
                while time.monotonic() < deadline and not rospy.is_shutdown():
                    with lock:
                        basic = state.get("basic")
                        alive = fresh(state.get("received"), time.monotonic(), 0.5)
                    if alive and basic == 1:
                        ok = True
                        message = "运动主机已恢复，basic=1，可重新站立/使能"
                        break
                    time.sleep(0.5)
                else:
                    message = "重启已执行，但等待 basic=1 超时"
        except Exception as error:  # noqa: BLE001 - report any recovery failure
            message = f"运动主机恢复异常：{error}"
        with lock:
            motion_recovery.update(state="done" if ok else "failed", message=message,
                                   finished_at=time.monotonic())
        emit("motion_recovery", ok=ok, message=message)

    def start_motion_recovery(now, reason):
        allowed, why = recovery_gate(now)
        if not allowed:
            return False, why
        motion_recovery.update(state="running", message="正在重启运动主机服务",
                               started_at=now, finished_at=0.0)
        threading.Thread(target=run_motion_recovery, daemon=True).start()
        emit("motion_recovery", ok=True, message="started", reason=reason)
        return True, "started"

    def local_control(request):
        with lock:
            now = time.monotonic()
            action = request.get("action")
            if action == "status":
                return dict(ok=True, owned=onboard_lease.valid(now), ready=onboard_ready(now),
                            armed=control["armed"], mode_confirmed=control["mode_confirmed"],
                            basic=state.get("basic"), motion_recovery=dict(motion_recovery))
            if action == "estop":
                result = estop_service(None)
                return dict(ok=result.success, message=result.message)
            if action == "acquire":
                velocity_body = state.get("velocity_body", [])
                yaw = state.get("angular", [])
                goal_velocity = feedback.get("goal_velocity", [])
                if (onboard_lease.token is not None or control["armed"] or operation_lock.locked()
                        or session["paused_reason"] not in ("", "release")
                        or not onboard_ready(now)
                        or len(velocity_body) < 2 or len(yaw) < 3 or len(goal_velocity) < 3
                        or not all(math.isfinite(v) and abs(v) <= ACQUIRE_MAX_LINEAR_M_S
                                   for v in velocity_body[:2])
                        or not (math.isfinite(yaw[2]) and abs(yaw[2]) <= ACQUIRE_MAX_YAW_RAD_S)
                        or not all(math.isfinite(v) and abs(v) <= ACQUIRE_MAX_GOAL_M_S
                                   for v in goal_velocity)):
                    raise ValueError("onboard_acquire_not_ready")
                cancel_operations()
                send(0.0, 0.0)
                session["paused_reason"] = ""
                start_session("onboard_explicit_acquire")
                stop_feedback.clear()
                return dict(ok=True, token=onboard_lease.acquire(time.monotonic()))
            if action == "reset_estop":
                if onboard_lease.token is not None or control["armed"]:
                    raise ValueError("reset_requires_disarmed")
                result = reset_estop_service(None)
                started, why = (False, "")
                if result.success:
                    # A software reset cannot clear the vendor firmware latch.
                    started, why = start_motion_recovery(now, "estop_reset")
                return dict(ok=result.success, message=result.message,
                            recovery=started, recovery_reason=why,
                            basic=state.get("basic"))
            if action == "recover_motion_host":
                started, why = start_motion_recovery(now, "explicit")
                if not started:
                    return dict(ok=False, message=why)
                return dict(ok=True, message="运动主机恢复已启动", pending=True)
            if action == "posture":
                target = request.get("target")
                if target not in ("stand", "lie"):
                    raise ValueError("invalid_posture_target")
                if onboard_lease.token is not None or control["armed"]:
                    raise ValueError("posture_requires_disarmed")
                if session["paused_reason"] == "estop":
                    raise ValueError("posture_refused_estop")
                if session["paused_reason"] == "remote_takeover":
                    raise ValueError("posture_refused_remote_takeover")
                if session["paused_reason"] == "release":
                    claimed, claim_message = onboard_claim(now)
                    if not claimed:
                        return dict(ok=False, message=claim_message)
                label, target_basic = ("standing", 6) if target == "stand" else ("lying", 1)
                worker = threading.Thread(target=posture_service(target_basic, label),
                                          args=(None,), daemon=True)
                worker.start()
                return dict(ok=True, message="姿态指令已提交，等待机器人确认", pending=True)
            if action not in ("prepare", "velocity", "stop"):
                raise ValueError("invalid_action")
            linear, angular = onboard_lease.velocity(request) if action == "velocity" else (0.0, 0.0)
            if action == "velocity":
                # UI 端到端可调：加速度来自命令本身，按桥侧硬上限钳制；缺失时
                # 回落常量并只告警一次（便于现场识别未升级的 host）。
                for index, key, bound in ((0, "max_accel_m_s2", MAX_FORWARD_ACCEL_M_S2),
                                          (1, "max_yaw_accel_rad_s2", MAX_YAW_ACCEL_RAD_S2)):
                    value = request.get(key)
                    if (isinstance(value, (int, float)) and not isinstance(value, bool)
                            and math.isfinite(value) and value > 0):
                        command_accel[index] = min(float(value), bound)
                    elif key not in request and not accel_warned[0]:
                        accel_warned[0] = True
                        emit("motion_accel_default",
                             message="velocity 未携带加速度上限，桥回落硬常量",
                             max_accel_m_s2=MAX_FORWARD_ACCEL_M_S2,
                             max_yaw_accel_rad_s2=MAX_YAW_ACCEL_RAD_S2)
            if action == "velocity" and not fresh(request.get("created_monotonic_s"), now, 0.1):
                raise ValueError("stale_local_command")
            onboard_lease.accept(request, now)
            if action == "stop":
                return dict(ok=True, stop_id=stop_onboard_lease("explicit_stop"))
            input_fault = onboard_lease_fault(now)
            if input_fault:
                if action == "velocity" and onboard_lease.token is not None:
                    return dict(ok=True, held=input_fault)
                raise ValueError("onboard_inputs_invalid")
            elif action == "prepare":
                if control["armed"] or not operation_lock.acquire(False):
                    raise ValueError("prepare_already_active")
                worker = threading.Thread(target=onboard_prepare, args=(onboard_lease.token,), daemon=True)
                worker.start()
            elif control["armed"] and control["mode_confirmed"]:
                command[:] = [linear, angular, now]
                command_keepalive[0] = bool(request.get("keepalive_frame"))
            elif linear or angular:
                raise ValueError("onboard_not_armed")
            return dict(ok=True)

    def motion_envelope(motion):
        """Bound sensor variation using explicitly measured calibration errors.

        Zero errors preserve exact measured bounds. Positive bounds must be
        calibrated, and every yaw endpoint is checked against the same deadline.
        """
        def finite(value):
            return (isinstance(value, (int, float)) and not isinstance(value, bool)
                    and fresh(value, value, 0.0))

        cfg = obstacle_calibration if isinstance(obstacle_calibration, dict) else {}
        linear_error = cfg.get("motion_linear_error_m_s", 0.0)
        yaw_error = cfg.get("motion_yaw_error_rad_s", 0.0)
        if not all(finite(value) and value >= 0 for value in (linear_error, yaw_error)):
            return None, None
        linear, yaw = motion["linear_m_s"], motion["angular_rad_s"]
        maximum_linear = cfg.get("max_linear_m_s")
        maximum_yaw = cfg.get("max_angular_rad_s")
        maximum_reverse = cfg.get("max_reverse_m_s", 0.0)
        if (not all(finite(value) for value in (linear, yaw, maximum_linear, maximum_yaw, maximum_reverse))
                or maximum_linear <= 0 or maximum_yaw <= 0
                or maximum_reverse < 0 or linear < -maximum_reverse
                or linear > maximum_linear or abs(yaw) > maximum_yaw):
            # Leave invalid motion/calibration classification to the main gate.
            return [motion], None
        low_linear = max(-maximum_reverse, linear - linear_error)
        high_linear = min(maximum_linear, linear + linear_error)
        low_yaw = max(-maximum_yaw, yaw - yaw_error)
        high_yaw = min(maximum_yaw, yaw + yaw_error)
        speeds = sorted(set((low_linear, high_linear))) if low_linear < 0 else [high_linear]
        variants = [dict(motion, linear_m_s=speed, angular_rad_s=turn)
                    for speed in speeds
                    for turn in sorted(set((low_yaw, high_yaw)))]
        return variants, (low_linear, high_linear, low_yaw, high_yaw)

    def watchdog():
        last_reason = None
        try:
            while not rospy.is_shutdown():
                with lock:
                    now = time.monotonic()
                    if onboard_lease is not None:
                        onboard_lease_fault(now)
                    request = list(command)
                    keepalive_frame = bool(command_keepalive[0])
                    current = dict(state)
                    current.update(feedback)
                    takeover = (fresh(feedback.get("command_received"), now, 0.3)
                                and max(abs(v) for v in feedback.get("joystick", [0.0])) >= 0.03)
                    if takeover and session["active"]:
                        # Zero before releasing the session to close the
                        # remote-takeover handover race.
                        send(0.0, 0.0)
                        stop_session("remote_takeover")
                    if (control.get("stream_attached") and not fresh(
                            control.get("stream_received"), now, 0.35)):
                        # SIGKILL/SSH failure can bypass stream cleanup. Cancel
                        # pending posture/prepare workers as well as velocities.
                        cancel_operations()
                        control["stream_attached"] = False
                        if session["active"]:
                            send(0.0, 0.0)
                            mode_packet(0x21010C02)
                        emit("control_stream_timeout", message="Motion disarmed; standby heartbeat continues")
                    v, w, reason = guarded_velocity(request, now, current,
                                                    control["armed"], control["mode_confirmed"],
                                                    control["depth_time"], velocity_limits)
                    if onboard_lease is not None and reason == "enabled" and not keepalive_frame:
                        # An unusually long tick may not translate into a larger velocity step.
                        elapsed = min(0.04, max(0.0, now - last_onboard_output[2]))
                        forward_accel = (command_accel[0] if command_accel[0] is not None
                                         else MAX_FORWARD_ACCEL_M_S2)
                        yaw_accel = (command_accel[1] if command_accel[1] is not None
                                     else MAX_YAW_ACCEL_RAD_S2)
                        v = limit_acceleration(v, last_onboard_output[0],
                                               forward_accel, elapsed)
                        w = limit_acceleration(w, last_onboard_output[1],
                                               yaw_accel, elapsed)
                    generation = session["generation"]
                    observation = obstacles["observation"]
                    input_error = obstacles["error"]
                    measured_linear = current.get("velocity_body", [])
                    measured_angular = current.get("angular", [])
                    motion = dict(received=current.get("received"),
                                  linear_m_s=(measured_linear[0] if isinstance(measured_linear, (list, tuple))
                                              and len(measured_linear) >= 1 else None),
                                  angular_rad_s=(measured_angular[2] if isinstance(measured_angular, (list, tuple))
                                                 and len(measured_angular) >= 3 else None))
                # Geometry never holds the heartbeat/control-cancellation lock.
                obstacle_status = dict(reason="not_evaluated", input_error=input_error,
                                       calibrated=(isinstance(obstacle_calibration, dict)
                                                   and obstacle_calibration.get("calibrated") is True),
                                       mode="motion_guard" if OBSTACLE_GATE_ENABLED else "diagnostic_only",
                                       velocity_guard_ready=False)
                obstacle_status["source_missing"] = observation is None
                obstacle_status["reverse_guard_enabled"] = bool(
                    OBSTACLE_GATE_ENABLED and obstacle_status["calibrated"]
                    and isinstance(obstacle_calibration.get("max_reverse_m_s"), (int, float))
                    and 0 < obstacle_calibration["max_reverse_m_s"] <= 0.10)
                motion_bounds = None
                if reason == "enabled" and OBSTACLE_GATE_ENABLED:
                    variants, motion_bounds = motion_envelope(motion)
                    if variants is None:
                        v, w = 0.0, 0.0
                        evaluated = dict(reason="invalid_motion_error_bounds")
                    else:
                        requested_velocity = (v, w)
                        for bounded_motion in variants:
                            v, w, evaluated = obstacle_guard_velocity(
                                requested_velocity, now, observation, obstacle_calibration,
                                bounded_motion, now + 0.02, time.monotonic)
                            if evaluated["reason"] not in ("clear", "stopped"):
                                break
                    obstacle_status.update(evaluated)
                    obstacle_status["motion_bounds"] = motion_bounds
                    if evaluated["reason"] not in ("clear", "stopped"):
                        reason = "obstacle_" + evaluated["reason"]
                elif reason == "enabled":
                    obstacle_status["reason"] = "gate_disabled"
                obstacle_status["velocity_guard_ready"] = bool(
                    OBSTACLE_GATE_ENABLED and obstacle_status.get("reason") in ("clear", "stopped"))
                with lock:
                    # Any cancellation, newer decision or changed actual motion
                    # invalidates work done outside the lock. Existing freshness
                    # gates are rechecked at the actual sending time.
                    send_now = time.monotonic()
                    latest = dict(state)
                    latest.update(feedback)
                    latest_request = list(command)
                    check_v, check_w, check_reason = guarded_velocity(
                        latest_request, send_now, latest, control["armed"], control["mode_confirmed"],
                        control["depth_time"], velocity_limits)
                    lease_fault = onboard_lease_fault(send_now) if onboard_lease is not None else ""
                    if lease_fault:
                        v, w, reason = 0.0, 0.0, lease_fault
                    elif session["generation"] != generation or latest_request[:2] != request[:2]:
                        v, w, reason = 0.0, 0.0, "decision_invalidated"
                    elif check_reason != "enabled":
                        v, w, reason = 0.0, 0.0, check_reason
                    elif send_now - now > 0.04:
                        v, w, reason = 0.0, 0.0, "obstacle_decision_timeout"
                    elif OBSTACLE_GATE_ENABLED and ((v or w) and not fresh(observation.get("received"), send_now,
                                                obstacle_calibration["sensor_timeout_s"])):
                        v, w, reason = 0.0, 0.0, "obstacle_stale_observation"
                    elif OBSTACLE_GATE_ENABLED and obstacles["observation"] is not observation:
                        v, w, reason = 0.0, 0.0, "obstacle_input_changed"
                    elif OBSTACLE_GATE_ENABLED and (v or w):
                        latest_linear = latest.get("velocity_body", [])
                        latest_yaw = latest.get("angular", [])
                        try:
                            covered_motion = (motion_bounds is not None
                                and motion_bounds[0] <= latest_linear[0] <= motion_bounds[1]
                                and motion_bounds[2] <= latest_yaw[2] <= motion_bounds[3])
                        except (IndexError, TypeError):
                            covered_motion = False
                        if not covered_motion:
                            v, w, reason = 0.0, 0.0, "obstacle_motion_outside_envelope"
                    if (onboard_lease is not None and onboard_lease.token is not None
                            and control["armed"] and not lease_fault
                            and reason not in ("enabled", "decision_invalidated", "command_timeout")
                            and not str(reason).startswith("obstacle_")):
                        stop_onboard_lease(reason)
                    # Do not let a velocity computed before release/estop be
                    # sent after that cancellation acquired the same lock.
                    if session["active"]:
                        send(v, w)
                    else:
                        v, w, reason = 0.0, 0.0, "control_released"
                    if onboard_lease is not None and not keepalive_frame:
                        last_onboard_output[:] = [v, w, send_now]
                depth_age = (now - control["depth_time"]
                             if control["depth_time"] > 0 else None)
                with lock:
                    session_snapshot = dict(session)
                    if onboard_lease is not None:
                        stop_feedback.observe(time.monotonic(), state, feedback)
                    stop_snapshot = stop_feedback.snapshot(time.monotonic())
                session_snapshot["heartbeat_age_s"] = (
                    round(now - session_snapshot["last_heartbeat"], 3)
                    if session_snapshot["active"]
                    and session_snapshot["last_heartbeat"] > 0 else None)
                diagnostic = dict(received_monotonic=now, requested=request,
                                  limits=velocity_limits,
                                  sent=[v, w], reason=reason, state=current,
                                  obstacle_guard=obstacle_status,
                                  depth_age_s=(None if depth_age is None
                                               else round(depth_age, 3)),
                                  depth_fresh=(depth_age is not None
                                               and 0.0 <= depth_age <= DEPTH_TIMEOUT_S),
                                  depth_source=depth_topic or "/airace/depth_received",
                                  command_source="onboard_local" if onboard_lease is not None else "host_ros",
                                  stop_feedback=stop_snapshot,
                                  control_session=session_snapshot,
                                  source_port=sender.getsockname()[1],
                                  control=dict(control),
                                  motion_recovery=dict(motion_recovery),
                                  packets_hex=[p.hex() for p in velocity_packets(v, w)])
                diagnostic_pub.publish(String(data=json.dumps(diagnostic)))
                if reason != last_reason:
                    emit("execution_gate", **diagnostic)
                    last_reason = reason
                time.sleep(0.04)
        except Exception as failure:
            emit("bridge_failure", error=str(failure))
            rospy.signal_shutdown("Execution watchdog failed")
        finally:
            for _ in range(5):
                with lock:
                    if session["active"]:
                        send(0.0, 0.0)
                time.sleep(0.02)

    command_server = None
    command_thread = None
    if onboard_lease is not None:
        if not depth_topic:
            raise RuntimeError("Exclusive onboard control requires ~onboard_depth_topic")
        velocity_limits = dict(max_forward_m_s=ONBOARD_MAX_FORWARD_M_S,
                               max_reverse_m_s=ONBOARD_MAX_REVERSE_M_S,
                               max_yaw_rad_s=ONBOARD_MAX_YAW_RAD_S)
        command_server = OnboardControlServer(control_socket_path, local_control)
        command_thread = threading.Thread(target=command_server.serve_forever, daemon=True)
        command_thread.start()
    thread = threading.Thread(target=watchdog)
    thread.start()
    emit("bridge_started", command_topic="/airace/cmd_vel")
    try:
        while not rospy.is_shutdown():
            try:
                packet, _ = receiver.recvfrom(2048)
            except socket.timeout:
                continue
            received = time.monotonic()
            raw_pub.publish(String(data=json.dumps(dict(received_monotonic=received,
                                                       packet_hex=packet.hex()))))
            if len(packet) == 12:
                code, value, kind = struct.unpack("<3i", packet)
                if code == 0x21010C03 and kind == 0:
                    with lock:
                        control["automatic_ack"] = received
                elif code == 0x21010C02 and kind == 0:
                    with lock:
                        control.update(armed=False, mode_confirmed=False, automatic_ack=0.0)
            command_report = decode_command(packet)
            if command_report is not None:
                with lock:
                    feedback.update(command_report, command_received=time.monotonic())
                continue
            report = decode_state(packet)
            if report is None:
                continue
            report["received"] = time.monotonic()
            with lock:
                previous_basic = last_basic[0]
                last_basic[0] = report.get("basic")
                report.update(feedback)
                report["automatic_ack_monotonic"] = control["automatic_ack"]
                state.update(report)
            if previous_basic is not None and previous_basic != report.get("basic"):
                basic = report.get("basic")
                emit("vendor_basic_transition", previous=previous_basic, current=basic,
                     protection=basic in (8, 9, 11),
                     recovery_required=basic in (8, 9, 11))
            state_pub.publish(String(data=json.dumps(report)))
    finally:
        bridge_stop.set()
        if command_server is not None:
            command_server.shutdown()
            command_thread.join()
            command_server.server_close()
            stop_onboard_lease("bridge_shutdown")
        else:
            detach_service(None)
        rospy.signal_shutdown("bridge exit")
        stop_session("bridge_exit")
        thread.join(2)
        heartbeat_thread.join(2)
        receiver.close()
        sender.close()


class Inputs(object):
    def __init__(self):
        self.state = None
        self.state_time = 0.0
        self.depth = None
        self.depth_time = 0.0
        self.depth_stamp_s = None
        self.last_depth_stamp_s = None
        self.lock = threading.Lock()
        self.camera = None
        self.color = None
        depth_topic = os.environ.get(
            "AIRACE_ONBOARD_DEPTH_TOPIC",
            load_perception_config().get("depth_topic", "/camera/aligned_depth_to_color/image_raw"))
        rospy.Subscriber("/airace/state", String, self.on_state, queue_size=1)
        rospy.Subscriber(depth_topic, Image, self.on_depth, queue_size=1)
        rospy.Subscriber("/camera/color/camera_info", CameraInfo,
                         self.on_camera, queue_size=1)
        rospy.Subscriber("/camera/color/image_raw", Image, self.on_color, queue_size=1)

    def on_state(self, message):
        self.state = json.loads(message.data)
        self.state_time = self.state.get("received", 0.0)

    def on_depth(self, message):
        received = time.monotonic()
        stamp_s = message.header.stamp.to_sec()
        age = rospy.Time.now().to_sec() - stamp_s
        if (not fresh(stamp_s, rospy.Time.now().to_sec(), 0.5)
                or self.last_depth_stamp_s is not None and stamp_s <= self.last_depth_stamp_s):
            return
        if message.encoding != "16UC1":
            return
        dtype = np.dtype(">u2" if message.is_bigendian else "<u2")
        data = np.ndarray((message.height, message.width), dtype=dtype,
                          buffer=message.data, strides=(message.step, 2))
        with self.lock:
            self.depth = data.astype(np.float64) * 0.001
            self.depth_time = received - age
            self.depth_stamp_s = stamp_s
            self.last_depth_stamp_s = stamp_s

    def on_camera(self, message):
        self.camera = list(message.K)

    def on_color(self, message):
        self.color = message

    def ready(self):
        now = time.monotonic()
        return (self.state is not None and self.depth is not None and self.camera is not None
                and fresh(self.state_time, now, 0.3)
                and fresh(self.state.get("command_received"), now, 0.3)
                and fresh(self.depth_time, now, 0.5))

    def wait(self):
        deadline = time.monotonic() + 15
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if self.ready():
                return
            time.sleep(0.05)
        raise RuntimeError("Fresh vendor state, aligned depth and camera intrinsics required")

    def cloud(self):
        with self.lock:
            full_depth = self.depth
            depth_time = self.depth_time
            stamp_s = self.depth_stamp_s
        depth = full_depth[::4, ::4]
        yy, xx = np.mgrid[0:full_depth.shape[0]:4, 0:full_depth.shape[1]:4]
        valid = (depth > 0.15) & (depth < 3.0)
        z = depth[valid]
        k = self.camera
        points = np.column_stack(((xx[valid] - k[2]) * z / k[0],
                                  (yy[valid] - k[5]) * z / k[4], z))
        return points, depth_time, stamp_s, float(np.mean(valid))

    def snapshot(self, output):
        import cv2
        with self.lock:
            depth = self.depth
            metadata = dict(camera=self.camera, state=self.state,
                            depth_timestamp_s=self.depth_time,
                            depth_device_timestamp_s=self.depth_stamp_s,
                            captured_monotonic=time.monotonic())
        if self.color is not None:
            msg = self.color
            data = np.ndarray((msg.height, msg.width, 3), dtype=np.uint8,
                              buffer=msg.data, strides=(msg.step, 3, 1)).copy()
            if msg.encoding == "rgb8":
                data = data[:, :, ::-1]
            cv2.imwrite(str(output / "camera.png"), data)
        np.save(str(output / "depth.npy"), depth)
        (output / "snapshot.json").write_text(json.dumps(metadata, indent=2))


def floor_plane(points):
    """Estimate a visible floor plane for this supervised flat-ground trial."""
    candidates = points[points[:, 1] > 0.0]
    if len(candidates) < 100:
        raise RuntimeError("Insufficient floor depth samples")
    random = np.random.RandomState(42)
    best = None
    best_count = 0
    for _ in range(150):
        a, b, c = candidates[random.choice(len(candidates), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        length = np.linalg.norm(normal)
        if length < 1e-6:
            continue
        normal /= length
        if normal[1] > 0:
            normal *= -1
        offset = -float(np.dot(normal, a))
        if normal[1] > -0.5 or not 0.08 < offset < 0.9:
            continue
        count = int(np.sum(np.abs(candidates.dot(normal) + offset) < 0.025))
        if count > best_count:
            best, best_count = (normal, offset), count
    if best is None or best_count < len(candidates) * 0.4:
        raise RuntimeError("No reliable floor plane")
    return best


def observation(inputs, plane):
    points, received, stamp_s, valid_fraction = inputs.cloud()
    normal, offset = plane
    height = points.dot(normal) + offset
    obstacles = points[(height > 0.06) & (height < 0.9)
                       & (np.abs(points[:, 0]) < 0.4)]
    rays = [(float(p[2]), float(-p[0]), True) for p in obstacles]
    return NavigationObservation(received, "camera_forward", rays,
                                 valid_fraction > 0.15, "realsense_rgbd",
                                 dict(device_timestamp_s=stamp_s)), valid_fraction


def pulse(inputs, publisher, depth_pub, output, plane, duration):
    started = time.monotonic()
    initial = list(inputs.state["position"][:2])
    records = []
    error = None
    try:
        while time.monotonic() - started < duration:
            obs, _ = observation(inputs, plane)
            if time.monotonic() - started >= duration:
                break
            if (not inputs.ready() or not obs.valid or inputs.state["error_state"]
                    or max(abs(v) for v in inputs.state["joystick"]) >= 0.03
                    or max(abs(v) for v in inputs.state["rpy_deg"][:2]) > 18
                    or np.linalg.norm(inputs.state["velocity_body"][:2]) > 0.18):
                raise RuntimeError("Calibration pulse interrupted by input or mode state")
            if any(p[0] < 0.65 for p in obs.points):
                raise RuntimeError("Forward stopping region is obstructed")
            message = Twist()
            message.linear.x = 0.02
            depth_pub.publish(Float64(data=obs.timestamp_s))
            publisher.publish(message)
            records.append(dict(elapsed_s=time.monotonic()-started,
                                state=dict(inputs.state), command_m_s=0.02))
            time.sleep(0.02)
    except Exception as failure:
        error = str(failure)
    finally:
        zero_started = time.monotonic()
        for _ in range(100):
            publisher.publish(Twist())
            records.append(dict(elapsed_s=time.monotonic()-started,
                                state=dict(inputs.state), command_m_s=0.0))
            time.sleep(0.02)
        final = list(inputs.state["position"][:2])
        last_positions = np.array([r["state"]["position"][:2] for r in records[-25:]])
        stop_span = float(np.linalg.norm(np.ptp(last_positions, axis=0)))
        feedback_seen = any(0.005 <= r["state"]["goal_velocity"][0] <= 0.04
                            for r in records)
        feedback_zero = max(abs(v) for v in inputs.state["goal_velocity"]) < 0.005
        result = dict(error=error, feedback_seen=feedback_seen, feedback_zero=feedback_zero,
                      initial_xy=initial, final_xy=final,
                      displacement_m=float(np.linalg.norm(np.array(final)-initial)),
                      stopping_position_span_m=stop_span, records=records,
                      maximum_duration_s=duration,
                      zero_started_monotonic=zero_started)
        (output / "pulse.json").write_text(json.dumps(result, indent=2))
        emit("pulse_finished", error=error, feedback_seen=feedback_seen,
             feedback_zero=feedback_zero, stopping_position_span_m=stop_span)
    if error or not feedback_seen or not feedback_zero or stop_span >= 0.015:
        raise RuntimeError("Calibration pulse acceptance failed")


def trial(args):
    rospy.init_node("airace_trial", anonymous=True)
    inputs = Inputs()
    publisher = rospy.Publisher("/airace/cmd_vel", Twist, queue_size=1)
    depth_pub = rospy.Publisher("/airace/depth_received", Float64, queue_size=1)
    inputs.wait()
    args.output.mkdir(parents=True, exist_ok=True)
    inputs.snapshot(args.output)
    emit("preflight", state=inputs.state, depth_shape=list(inputs.depth.shape),
         valid_fraction=float(np.mean(inputs.depth > 0)), camera=inputs.camera)
    if args.role == "preflight":
        return
    if inputs.state["basic"] != 6:
        raise RuntimeError("Robot must be standing in force-control mode before the trial")
    publishers, _, _ = rospy.get_master().getSystemState()[2]
    owners = next((nodes for topic, nodes in publishers if topic == "/airace/cmd_vel"), [])
    if owners != [rospy.get_name()]:
        raise RuntimeError("The trial must be the sole /airace/cmd_vel publisher")
    positions = []
    for _ in range(20):
        if (not inputs.ready() or
                inputs.state.get("error_state", 0)
                or max(abs(v) for v in inputs.state["joystick"]) >= 0.03):
            raise RuntimeError("Fresh feedback and centered remote joysticks required")
        positions.append(inputs.state["position"][:2])
        time.sleep(0.1)
    if np.linalg.norm(np.ptp(np.array(positions), axis=0)) > 0.025:
        raise RuntimeError("Robot must be stationary before starting the trial")
    plane = floor_plane(inputs.cloud()[0])
    emit("floor", normal=plane[0].tolist(), offset_m=plane[1])
    if args.role == "pulse":
        pulse(inputs, publisher, depth_pub, args.output, plane, args.pulse_duration)
        return
    settings = dict(TRIAL_SETTINGS)
    controller = NavigationController(settings)
    plan = PlanResult("path_found", [(0.0, 0.0), (0.5, 0.0)], (0.5, 0.0), (0.5, 0.0))
    origin = inputs.state["position"][:2]
    yaw0 = math.radians(inputs.state["rpy_deg"][2])
    started = time.monotonic()
    status = "starting"
    records = []
    events = (args.output / "events.jsonl").open("x", buffering=1)
    events.write(json.dumps(dict(event="configuration", settings=settings,
                                goal=[0.5, 0.0], origin_xy=origin, yaw0_rad=yaw0)) + "\n")
    try:
        while not rospy.is_shutdown():
            now = time.monotonic()
            if not inputs.ready() or inputs.state["basic"] != 6:
                raise RuntimeError("Lost fresh sensors or standing mode")
            if max(abs(v) for v in inputs.state["joystick"]) >= 0.03:
                raise RuntimeError("Remote joystick takeover detected")
            if np.linalg.norm(inputs.state["velocity_body"][:2]) > 0.18:
                raise RuntimeError("Measured speed exceeded trial limit")
            if max(abs(v) for v in inputs.state["rpy_deg"][:2]) > 18:
                raise RuntimeError("Body tilt exceeded trial limit")
            dx, dy = np.array(inputs.state["position"][:2]) - origin
            x = float(dx * math.cos(yaw0) + dy * math.sin(yaw0))
            y = float(-dx * math.sin(yaw0) + dy * math.cos(yaw0))
            yaw = math.radians(inputs.state["rpy_deg"][2]) - yaw0
            yaw = math.atan2(math.sin(yaw), math.cos(yaw))
            if abs(y) > 0.12 or x < -0.08 or x > 0.6 or abs(yaw) > 0.3:
                raise RuntimeError("Measured motion exceeded the 0.5 m trial envelope")
            obs, fraction = observation(inputs, plane)
            now = time.monotonic()
            decision = controller.update(now, (x, y, yaw), plan, obs, now - started)
            status = decision.status
            command = decision.command
            if status == "navigating" and command.linear_x_m_s == 0:
                raise RuntimeError("Depth obstacle in the forward stopping region")
            msg = Twist()
            msg.linear.x = min(command.linear_x_m_s, max(0.015, (0.5 - x) * 0.5))
            msg.angular.z = command.angular_z_rad_s
            depth_pub.publish(Float64(data=obs.timestamp_s))
            publisher.publish(msg)
            row = dict(elapsed_s=now-started, x_m=x, y_m=y, yaw_rad=yaw,
                       status=status, command_m_s=msg.linear.x, valid_fraction=fraction,
                       measured_m_s=inputs.state["velocity_body"][0])
            row["goal_velocity"] = inputs.state["goal_velocity"]
            events.write(json.dumps(dict(event="control_tick", now_s=now,
                                         elapsed_s=now-started, pose=[x, y, yaw],
                                         observation=dict(timestamp_s=obs.timestamp_s,
                                                          frame_id=obs.frame_id, points=obs.points,
                                                          valid=obs.valid, source=obs.source,
                                                          metadata=obs.metadata),
                                         status=status,
                                         core_command=[command.linear_x_m_s, command.angular_z_rad_s],
                                         sent_command=[msg.linear.x, msg.angular.z],
                                         state=inputs.state)) + "\n")
            records.append(row)
            if len(records) % 10 == 0:
                emit("progress", **row)
            if status != "navigating":
                break
            time.sleep(0.05)
    except Exception as error:
        status = "failed"
        emit("trial_error", error=str(error))
        raise
    finally:
        stop_positions = []
        for _ in range(20):
            publisher.publish(Twist())
            stop_positions.append(list(inputs.state["position"][:2]))
            time.sleep(0.05)
        stop_span = float(np.linalg.norm(np.ptp(np.array(stop_positions[5:]), axis=0)))
        stopped = (inputs.ready() and stop_span < 0.015
                   and max(abs(v) for v in inputs.state["goal_velocity"]) < 0.005
                   and np.linalg.norm(inputs.state["velocity_body"][:2]) < 0.06)
        result = dict(status=status, stopped=bool(stopped), records=records,
                      final_state=inputs.state, origin_xy=origin,
                      goal_distance_m=0.5, floor_normal=plane[0].tolist(),
                      floor_offset_m=plane[1], stopping_position_span_m=stop_span)
        result["现场确认"] = "pending"
        result["外部距离复核"] = "pending"
        final_dx, final_dy = np.array(inputs.state["position"][:2]) - origin
        result["final_forward_m"] = float(final_dx * math.cos(yaw0) + final_dy * math.sin(yaw0))
        result["final_lateral_m"] = float(-final_dx * math.sin(yaw0) + final_dy * math.cos(yaw0))
        result["distance_within_tolerance"] = 0.45 <= result["final_forward_m"] <= 0.55
        (args.output / "trial.json").write_text(json.dumps(result, indent=2))
        events.close()
        emit("trial_finished", status=status, stopped=bool(stopped), samples=len(records))
    if status != "goal_reached" or not stopped or not result["distance_within_tolerance"]:
        raise RuntimeError("Trial did not reach the goal and confirm a stop")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("role", choices=("bridge", "preflight", "pulse", "mission"))
    parser.add_argument("--output", type=Path, default=ROOT / "trial")
    parser.add_argument("--pulse-duration", type=float, choices=(0.2, 2.0), default=0.2)
    parser.add_argument("--onboard-control-socket")
    args = parser.parse_args()
    if args.role == "bridge":
        bridge(args.onboard_control_socket)
    else:
        trial(args)


if __name__ == "__main__":
    main()
