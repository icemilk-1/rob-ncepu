"""ROS1-side JSON stream, compatible with the robot's Python 2.7 runtime.

本文件不参与上位机进程，而是由 ``ssh_ros.py`` 通过 SSH 把源码 base64 后
在机载感知主机（192.168.1.103，已注册终端）上用 ``python -u -c`` 执行。

数据面（机载 -> 上位机，一行一条 JSON）
---------------------------------------
* ``{"type":"state","data":{...}}``     对照 ``/airace/state``（≤10 Hz）
* ``{"type":"execution","data":{...}}`` ``/airace/execution`` 原样转发，并附加
  ``host_ui_depth_age_s``（机载侧深度帧龄，供上位机就绪清单展示）
* ``{"type":"map","data":{...}}``       ``/projected_map``
* ``{"type":"sensor","data":{...}}``    相机 JPEG / 激光点云预览
* ``{"type":"control","data":{...}}``   prepare/disarm/posture/estop 回执
* ``{"type":"heartbeat","data":{...}}`` ping 回执
* ``{"type":"ready","data":{}}``        初始化完成

命令面（上位机 -> 机载 stdin，一行一条 JSON）
---------------------------------------------
* ``{"linear":0.0,"angular":0.0}``  速度指令（0.3 s 无新指令自动补零）
* ``{"action":"prepare"}``          ``/airace/prepare``（Trigger 服务，最多阻塞 3 s）
* ``{"action":"disarm"}``           ``/airace/disarm``（Trigger 服务）
* ``{"action":"posture","target":"stand"|"lie"}``
  由**机载进程**发心跳 ``0x21040001``（≥5 Hz）+ **单次** ``0x21010202``，
  轮询 ``/airace/state.basic`` 到目标（stand→6，lie→1）或超时；结果回执。
* ``{"action":"estop"}``            由机载进程发 ``0x21010C0E`` 三次
* ``{"action":"ping"}``             回 ``heartbeat``

为什么要由机载代发厂商指令
--------------------------
厂商 Lite2 的 ``0x2*******`` 指令同一时刻只接受一个终端下发。当前实机
``jy_exe`` 按已登记源 IP 的顺序仲裁，只有首位终端的此类指令被处理。因此
``POSTURE_TOGGLE`` / ``ESTOP`` / ``HEARTBEAT`` 全部由 192.168.1.103 的机载
进程发送；Windows 侧只发高层 JSON 命令。

深度心跳时钟源
--------------
机载 execution guard（``lite2_sim/hardware/execution_guard.py`` 的 ``fresh``）
用 ``time.monotonic()`` 比较 ``/airace/depth_received`` 的 Float64 值：
``0 ≤ now - value ≤ 0.5``。所以这里发布的是 **monotonic 时钟**，不能用
``rospy.Time.now().to_sec()``（墙钟 ~1.79e9 会让差值为负，永远 stale_depth）。
Python 2.7 通过 ctypes 调用 ``clock_gettime(CLOCK_MONOTONIC)``，失败时尝试
``monotonic`` 包；时钟不可用则拒绝启动。
深度断流超过 0.5 s 立即停发，恢复收到新帧后重新发布（≥2 Hz）。
"""
import base64
import atexit
import binascii
import json
import math
import os
import platform
import signal
import subprocess
import select
import socket
import struct
import sys
READ_ONLY = "--read-only" in sys.argv
LOCAL_SESSION = "--local-session" in sys.argv
import threading
import time
import zlib

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
import tf
from std_msgs.msg import Float32, Float64, String
from std_srvs.srv import Trigger
from sensor_msgs.msg import Image, Imu, PointCloud2
from sensor_msgs import point_cloud2
import cv2
import numpy as np

# ---------------------------------------------------------------------------
# 厂商指令（V1.2.3）
# ---------------------------------------------------------------------------
HEARTBEAT_CODE = 0x21040001
ESTOP_CODE = 0x21010C0E
POSTURE_TOGGLE_CODE = 0x21010202
VENDOR_ADDRESS = ("192.168.1.120", 43893)
POSTURE_TARGETS = {"stand": 6, "lie": 1}

#: 深度帧龄阈值（与机载 execution_guard 一致）
DEPTH_FRESH_S = 0.5
#: 发布者仅用于避免重复启动；就绪还必须验证实际新鲜点云。
LIDAR_TOPIC = "/rslidar_points"
RUNTIME_LOCK = "/tmp/airace_runtime.lock"
LIDAR_PID = "/tmp/airace_lidar.pid"
LIDAR_LOG = "/tmp/airace_lidar.log"
LIDAR_START_TIMEOUT_S = 8.0
LIDAR_MAX_AGE_S = 1.0
#: roslaunch 的 stdout/stderr 追加日志（启动失败时从尾部取诊断信息）
MAPPING_LOG = "/tmp/airace_mapping.log"
#: 失败回执里附带的日志尾部字节数
MAPPING_LOG_TAIL_BYTES = 800
#: /odom 回调里 localization 回执的节流周期（≤10 Hz，避免 SSH 单流被刷满）
LOCALIZATION_EMIT_PERIOD_S = 0.1


def _finite(value):
    """Python 2.7 没有 math.isfinite（3.2+ 才加入）。"""
    return not (math.isnan(value) or math.isinf(value))


#: /airace/depth_received 发布周期：10 Hz（要求 ≥2 Hz）
DEPTH_PUBLISH_PERIOD_S = 0.1
#: 姿态窗口内心跳周期：5 Hz（厂商要求 >1 Hz，这里留足余量）
POSTURE_HEARTBEAT_PERIOD_S = 0.2
#: 姿态确认超时（秒）；实际等待由机载 bridge 执行。
POSTURE_TIMEOUT_S = 20.0
#: 服务调用等待 ROS master 的超时（秒）
SERVICE_WAIT_S = 2.0

#: 单调时钟：必须与机载 execution_guard（Python 3 time.monotonic）同源。
#: py3 直接可用；机载 Python 2.7 没有 time.monotonic，用 ctypes 调
#: clock_gettime(CLOCK_MONOTONIC)，它与 py3 的 time.monotonic 是同一内核时钟。
#: 禁止静默退化为墙钟（否则桥接的 fresh() 永远判定 stale_depth）。
def _monotonic_from_ctypes():
    import ctypes
    import ctypes.util

    libc = ctypes.CDLL(ctypes.util.find_library("c") or "libc.so.6",
                       use_errno=True)

    class Timespec(ctypes.Structure):
        _fields_ = [("tv_sec", ctypes.c_long), ("tv_nsec", ctypes.c_long)]

    def read_clock():
        value = Timespec()
        if libc.clock_gettime(1, ctypes.byref(value)) != 0:
            raise RuntimeError("clock_gettime(CLOCK_MONOTONIC) failed")
        return float(value.tv_sec) + float(value.tv_nsec) / 1e9

    return read_clock


try:
    monotonic = time.monotonic
except AttributeError:  # pragma: no cover - 机载 Python 2.7 路径
    try:
        monotonic = _monotonic_from_ctypes()
    except Exception:  # pragma: no cover
        try:
            from monotonic import monotonic  # type: ignore
        except ImportError:
            raise RuntimeError(
                "无法获得单调时钟（time.monotonic / clock_gettime / monotonic 均不可用）；"
                "深度心跳将与机载 execution_guard 不同源，拒绝启动以避免错误的运动门禁")
        if monotonic is time.time:  # pragma: no cover - 禁止墙钟退化
            raise RuntimeError("monotonic 包退化为墙钟，拒绝启动")


write_lock = threading.Lock()
last_state = [0.0]
#: 上一次 localization 回执时间（“≤10 Hz”节流的模块级状态）
last_localization_emit = [0.0]
# Bounded source-stamped samples for a map->odom publisher that trails /odom.
pending_odometry = []
LOCALIZATION_BUFFER_SIZE = 64
LOCALIZATION_MAX_AGE_S = 1.5
LOCALIZATION_FUTURE_TOLERANCE_S = 0.25
sensor_times = {}
#: 最近一次新鲜深度帧的 monotonic 时间戳（0 表示尚未收到）
# Source-stamped depth freshness.  Keep aligned and raw streams independent so
# a repeated frame on one topic cannot refresh the other stream's watchdog.
depth_sources = {"aligned": {"stamp": None, "received": 0.0},
                 "raw": {"stamp": None, "received": 0.0}}
# Effective freshness heartbeat (host monotonic seconds), kept for the bridge
# protocol and execution diagnostics.
depth_time = [0.0]
#: 最近一次 /airace/state 的 basic（姿态轮换确认依据）
latest_basic = [None]
# Immutable callback snapshots used only by explicit legacy estop recovery.
latest_vendor_state = [None]
latest_execution = [None]
mapping_lock = threading.Lock()
MAPPING_LAUNCH = "/home/ysc/airace_deployment_20261114/hardware/navigation_mapping.launch"
MAPPING_PID = "/tmp/airace_mapping.pid"


def mapping_pid():
    try:
        with open(MAPPING_PID) as stream:
            pid = int(stream.read().strip())
        with open("/proc/%s/cmdline" % pid, "rb") as stream:
            args = stream.read().decode("utf-8").split("\x00")
        if MAPPING_LAUNCH in args:
            return pid
    except (IOError, OSError, ValueError):
        pass
    return None


def lidar_driver_running():
    """探测 /rslidar_points 是否已有发布者。

    返回 True（已有发布者，不应再起第二驱动）、False（无发布者）
    或 None（rosgraph 检测失败，此时不得推断驱动不存在或传感器已就绪）。
    注意 getSystemState 是远端调用，可能抛异常（master 重载/网络抖动），必须兜底。
    """
    try:
        code, message, state = rospy.get_master().getSystemState()
        if code != 1:
            raise RuntimeError("ROS master getSystemState failed: %s" % message)
        for topic, nodes in state[0]:
            if str(topic) == LIDAR_TOPIC and nodes:
                return True
        return False
    except Exception:
        return None


def lidar_runtime_pid():
    """Recognize only our still-running standalone launch, not a recycled PID."""
    try:
        with open(LIDAR_PID) as stream:
            pid = int(stream.read().strip())
        if pid <= 0:
            return None
        with open("/proc/%s/cmdline" % pid, "rb") as stream:
            arguments = stream.read().decode("utf-8").split("\x00")
        if "rs_lidar_16.launch" in arguments:
            return pid
    except (IOError, OSError, ValueError):
        pass
    return None


def lidar_cloud_age(message):
    """Return source age only for nonempty, finite, fresh PointCloud2 data."""
    try:
        stamp = float(message.header.stamp.to_sec())
        age = float(rospy.Time.now().to_sec()) - stamp
        if (not _finite(stamp) or stamp <= 0 or not _finite(age)
                or age < 0 or age > LIDAR_MAX_AGE_S
                or message.width * message.height <= 0 or not message.data):
            return None
        for point in point_cloud2.read_points(message, field_names=("x", "y", "z"),
                                              skip_nans=True):
            if all(_finite(float(value)) for value in point):
                return age
    except Exception:
        pass
    return None


def ensure_lidar_runtime():
    """Reuse/start the sensor alone under the runtime lock, then verify real data.

    The PID record also prevents duplicate launches while ROS registration is
    delayed. A registered publisher without fresh points is a sensor failure,
    never a reason to start another driver.
    """
    if READ_ONLY:
        raise RuntimeError("只读连接不启动雷达驱动")
    import fcntl

    with open(RUNTIME_LOCK, "a") as guard:
        fcntl.flock(guard, fcntl.LOCK_EX)
        present = lidar_driver_running()
        if present is None:
            raise RuntimeError("雷达发布者检测失败，未启动额外驱动；请检查 ROS master")
        pid = lidar_runtime_pid()
        started = False
        process = None
        if not present and pid is None:
            arguments = ["bash", "-c",
                         ". /home/ysc/jueying_mapping_localization_ws/devel/setup.bash && "
                         "exec roslaunch rslidar_pointcloud rs_lidar_16.launch"]
            with open(LIDAR_LOG, "ab") as log:
                with open(os.devnull, "rb") as stdin:
                    process = subprocess.Popen(arguments, stdin=stdin, stdout=log,
                                               stderr=log, close_fds=True,
                                               preexec_fn=os.setsid)
            pid = process.pid
            with open(LIDAR_PID, "w") as stream:
                stream.write(str(pid))
            started = True
        deadline = monotonic() + LIDAR_START_TIMEOUT_S
        while monotonic() < deadline and not rospy.is_shutdown():
            if process is not None and process.poll() is not None:
                raise RuntimeError("雷达驱动启动失败，请检查 %s" % LIDAR_LOG)
            present = lidar_driver_running()
            if present is None:
                raise RuntimeError("雷达发布者检测失败，保留已有驱动；请检查 ROS master")
            if present:
                try:
                    message = rospy.wait_for_message(
                        LIDAR_TOPIC, PointCloud2, timeout=min(0.5, max(
                            0.01, deadline - monotonic())))
                except Exception:
                    message = None
                if message is not None:
                    age = lidar_cloud_age(message)
                    if age is not None:
                        return {"started": started, "pid": pid,
                                "points": int(message.width * message.height), "age_s": age}
            time.sleep(0.05)
        raise RuntimeError("雷达未就绪：未收到非空新鲜点云；未重复启动驱动，请检查供电、网络及 %s"
                           % LIDAR_LOG)


def lidar_runtime_worker():
    """Optional sensor recovery must never interrupt the control heartbeat."""
    try:
        detail = ensure_lidar_runtime()
        detail.update(component="激光雷达", state="ready",
                      message="雷达点云已就绪（%s）" % (
                          "已独立启动驱动" if detail["started"] else "复用机载雷达驱动"))
        emit("runtime", detail)
    except Exception as error:
        emit("runtime", {"component": "激光雷达", "state": "failed", "message": str(error)})


def start_lidar_recovery():
    if not READ_ONLY:
        _start_worker(lidar_runtime_worker)


def mapping_log_tail():
    """读取建图日志末尾约 800 字节，去换行并截断（现场排障用）。"""
    try:
        size = os.path.getsize(MAPPING_LOG)
        with open(MAPPING_LOG, "rb") as stream:
            stream.seek(max(0, size - MAPPING_LOG_TAIL_BYTES), os.SEEK_SET)
            raw = stream.read(MAPPING_LOG_TAIL_BYTES)
    except (IOError, OSError):
        return ""
    text = raw.decode("utf-8", "replace")
    return " ".join(text.split())[:MAPPING_LOG_TAIL_BYTES]


def mapping_worker(action):
    if not mapping_lock.acquire(False):
        emit("control", {"action": action, "success": False,
                         "message": "建图操作正在执行"})
        return
    message = "建图已停止"
    try:
        pid = mapping_pid()
        if action == "mapping_start" and pid is None:
            # 与后台恢复共用同一进程锁和独立驱动；SLAM launch 不再启动第二驱动。
            ensure_lidar_runtime()
            arguments = ["roslaunch", MAPPING_LAUNCH]
            message = "建图进程已启动（雷达点云已验证，地图及定位仍需等待）"
            with open(MAPPING_LOG, "ab") as log:
                with open(os.devnull, "rb") as stdin:
                    process = subprocess.Popen(arguments,
                                               stdin=stdin, stdout=log, stderr=log,
                                               close_fds=True, preexec_fn=os.setsid)
            with open(MAPPING_PID, "w") as stream:
                stream.write(str(process.pid))
            time.sleep(1.0)
            if process.poll() is not None:
                raise RuntimeError("建图进程退出，请检查 /tmp/airace_mapping.log")
        elif action == "mapping_stop" and pid is not None:
            os.kill(pid, signal.SIGINT)
            deadline = monotonic() + 12.0
            while mapping_pid() is not None and monotonic() < deadline:
                time.sleep(0.1)
            if mapping_pid() is not None:
                raise RuntimeError("建图进程尚未退出，请检查机载日志")
        elif action == "mapping_start":
            message = "建图已在运行"
        emit("control", {"action": action, "success": True, "message": message})
    except Exception as error:
        message = str(error)
        if action == "mapping_start":
            # 启动失败/进程早退：把机载日志尾部拼进回执，方便现场直接排障
            tail = mapping_log_tail()
            if tail:
                message = "%s；机载日志尾部：%s" % (message, tail)
        emit("control", {"action": action, "success": False, "message": message})
    finally:
        mapping_lock.release()

_vendor_socket = [None]
_vendor_lock = threading.Lock()
#: 正在执行的姿态/急停任务数，避免同一窗口重复下发轮换指令
_command_busy = [False]
_command_busy_lock = threading.Lock()
_control_cleanup_started = [False]


def emit(kind, data):
    line = json.dumps({"type": kind, "data": data}) + "\n"
    with write_lock:
        sys.stdout.write(line)
        sys.stdout.flush()


def ensure_runtime():
    """控制链路连接时恢复重启后缺失的执行桥接和深度驱动。"""
    import fcntl

    with open(RUNTIME_LOCK, "a") as guard:
        fcntl.flock(guard, fcntl.LOCK_EX)
        code, message, system = rospy.get_master().getSystemState()
        if code != 1:
            raise RuntimeError("ROS master unavailable: %s" % message)
        publishers = dict(system[0])
        services = dict(system[2])
        bridge_registered = any(services.get(name) for name in (
            "/airace/acquire", "/airace/detach", "/airace/claim"))
        jobs = []
        if not publishers.get("/airace/state") and not bridge_registered:
            jobs.append(("执行桥接", ["python3", "-u", "lite2_live.py", "bridge"],
                         os.path.dirname(MAPPING_LAUNCH), "/tmp/airace_bridge.log"))
        if not (publishers.get("/camera/aligned_depth_to_color/image_raw")
                or publishers.get("/camera/depth/image_rect_raw")):
            jobs.append(("深度相机", ["bash", "-c",
                         ". /home/ysc/realsense-driver-jetson/devel/setup.bash && "
                         "exec roslaunch realsense2_camera rs_camera_424_240.launch depth_fps:=15 color_fps:=15 align_depth:=true"],
                         None, "/tmp/airace_camera_recovery.log"))
        for name, arguments, directory, log_path in jobs:
            try:
                with open(log_path, "ab") as log:
                    with open(os.devnull, "rb") as stdin:
                        process = subprocess.Popen(arguments, cwd=directory, stdin=stdin,
                                                   stdout=log, stderr=log, close_fds=True,
                                                   preexec_fn=os.setsid)
                time.sleep(0.5)
                if process.poll() is not None:
                    raise RuntimeError("%s启动失败，请检查 %s" % (name, log_path))
            except Exception as error:
                if name != "深度相机":
                    raise
                emit("runtime", {"component": name, "message": str(error),
                                 "ready": False})
                continue
            emit("runtime", {"component": name, "pid": process.pid, "message": "已启动"})
        # 防止另一个连接在 ROS 发布者尚未注册时再次启动同一组件。
        if jobs or bridge_registered:
            deadline = monotonic() + 8.0
            while monotonic() < deadline:
                code, message, system = rospy.get_master().getSystemState()
                if code == 1:
                    publishers = dict(system[0])
                    if publishers.get("/airace/state"):
                        if not (publishers.get("/camera/depth/image_rect_raw")
                                or publishers.get("/camera/aligned_depth_to_color/image_raw")):
                            emit("runtime", {"component": "深度相机", "ready": False,
                                 "message": "相机尚未就绪，保留状态与恢复通道；运动受深度时效门禁约束"})
                        return
                time.sleep(0.1)
            raise RuntimeError("执行桥接发布者未就绪，请检查机载启动日志")


def _send_vendor(code, value=0):
    """由机载端（.103）向运动主机发 12 字节简单指令。"""
    if READ_ONLY:
        raise RuntimeError("Read-only receiver")
    packet = struct.pack("<3i", int(code), int(value), 0)
    with _vendor_lock:
        if _vendor_socket[0] is None:
            _vendor_socket[0] = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        _vendor_socket[0].sendto(packet, VENDOR_ADDRESS)


def _begin_command(name):
    """标记命令窗口开始；同一时刻只允许一个姿态/急停窗口。"""
    with _command_busy_lock:
        if _command_busy[0]:
            return False
        _command_busy[0] = True
        return True


def _end_command():
    with _command_busy_lock:
        _command_busy[0] = False


# ---------------------------------------------------------------------------
# 传感器回调
# ---------------------------------------------------------------------------
def image_received(message, name):
    now = time.time()
    if now - sensor_times.get(name, 0) < 0.5:
        return
    sensor_times[name] = now
    if message.encoding == "16UC1":
        data = np.ndarray((message.height, message.width),
                          dtype=">u2" if message.is_bigendian else "<u2",
                          buffer=message.data,
                          strides=(message.step, 2)).copy()
        valid = data[data > 0]
        preview = cv2.applyColorMap(
            np.uint8(np.clip(data / 5000.0, 0, 1) * 255), cv2.COLORMAP_JET)
        preview[data == 0] = 0
        extra = {"valid_percent": round(float(valid.size) / data.size * 100, 1),
                 "median_m": round(float(np.median(valid)) / 1000, 3)
                 if valid.size else None}
    else:
        preview = np.ndarray((message.height, message.width, 3),
                             dtype=np.uint8, buffer=message.data,
                             strides=(message.step, 3, 1)).copy()
        if message.encoding == "rgb8":
            preview = cv2.cvtColor(preview, cv2.COLOR_RGB2BGR)
        extra = {}
    ok, encoded = cv2.imencode(".jpg", preview, [cv2.IMWRITE_JPEG_QUALITY, 75])
    if ok:
        extra.update({"name": name, "width": message.width,
                      "height": message.height,
                      "stamp": message.header.stamp.to_sec(),
                      "jpeg": base64.b64encode(encoded.tobytes()).decode("ascii")})
        emit("sensor", extra)


def depth_image_received(message, source="aligned"):
    """Accept only advancing, source-fresh depth timestamps.

    ROS time is used only to validate the sensor stamp; the exported heartbeat
    remains host monotonic time for the execution guard.
    """
    try:
        stamp = float(message.header.stamp.to_sec())
        ros_now = float(rospy.Time.now().to_sec())
        if stamp <= 0.0 or ros_now - stamp < 0.0 or ros_now - stamp > DEPTH_FRESH_S:
            return
        slot = depth_sources["raw" if source == "raw" else "aligned"]
        if slot["stamp"] is not None and stamp <= slot["stamp"]:
            return
        received = monotonic()
        # Translate the ROS source stamp into the same host monotonic domain;
        # the heartbeat therefore represents the image sample, not callback
        # arrival time.
        slot["stamp"], slot["received"] = stamp, received - (ros_now - stamp)
        depth_time[0] = max(item["received"] for item in depth_sources.values()
                             if item["stamp"] is not None)
    except Exception:
        return
    image_received(message, "depth")


def raw_packet_received(message):
    """解析 /airace/raw_packet：只提取厂商复杂上报（关节温度/角度/角速度）。

    这些包由厂商按需主动上报（温度仅过温时），因此 UI 必须允许"无数据"。
    频控 5 Hz，避免 SSH 单流被 50 Hz 原始包占满。
    """
    now = time.time()
    try:
        raw = str(message.data).strip()
        # New bridge format is JSON {packet_hex: ...}; retain old bare hex.
        try:
            envelope = json.loads(raw)
            raw = str(envelope.get("packet_hex", ""))
        except (TypeError, ValueError):
            pass
        packet = binascii.unhexlify(raw)
    except (TypeError, ValueError, binascii.Error):
        return
    if len(packet) < 12:
        return
    try:
        code, size, kind = struct.unpack_from("<3i", packet, 0)
    except struct.error:
        return
    if kind != 1 or size <= 0 or size % 4 or len(packet) < 12 + size:
        return
    # Over-temperature packets are event notifications and must not be lost
    # behind the ordinary complex-packet display throttle.
    if code != 0x11050400:
        if now - sensor_times.get("raw_packet", 0.0) < 0.2:
            return
        sensor_times["raw_packet"] = now
    if code == 0x11050400 and size == 48:
        values = list(struct.unpack_from("<12i", packet, 12))
        emit("health", {"joint_temperature_c": values, "max_c": max(values),
                        "source": "0x11050400", "stamp": now})
    elif code == 0x0902 and size == 96:
        values = list(struct.unpack_from("<12d", packet, 12))
        if all(_finite(value) for value in values):
            emit("health", {"joint_angles_rad": values, "source": "0x0902",
                            "stamp": now})
    elif code == 0x0903 and size == 96:
        values = list(struct.unpack_from("<12d", packet, 12))
        if all(_finite(value) for value in values):
            emit("health", {"joint_velocities_rad_s": values, "source": "0x0903",
                            "stamp": now})


def temperature_received(message):
    """板载/雷达温度（/temperature，Float32，cloud_node 发布）。

    只读模式下也允许采集；用于健康卡展示，不参与任何运动判断。
    """
    now = time.time()
    if now - sensor_times.get("temperature", 0.0) < 1.0:
        return
    sensor_times["temperature"] = now
    try:
        value = float(message.data)
    except (TypeError, ValueError):
        return
    if _finite(value):
        emit("health", {"temperature_c": round(value, 1),
                        "temperature_source": "/temperature", "stamp": now})


def cloud_received(message):
    now = time.time()
    if now - sensor_times.get("lidar", 0) < 0.5:
        return
    sensor_times["lidar"] = now
    total = message.width * message.height
    stride = max(1, total // 1800)
    points = []
    valid = 0
    for point in point_cloud2.read_points(message,
                                          field_names=("x", "y", "z"),
                                          skip_nans=True):
        valid += 1
        if valid % stride == 0:
            points.append([round(float(v), 3) for v in point])
    emit("sensor", {"name": "lidar", "points": points, "total": total,
                    "valid": valid, "frame": message.header.frame_id,
                    "stamp": message.header.stamp.to_sec()})


imu_emit_times = {}


def imu_received(message, topic):
    """Forward bounded, source-stamped IMU samples for navigation diagnostics."""
    now = monotonic()
    if now - imu_emit_times.get(topic, 0.0) < 0.1:
        return
    imu_emit_times[topic] = now
    stamp = message.header.stamp.to_sec()
    orientation = [message.orientation.x, message.orientation.y,
                   message.orientation.z, message.orientation.w]
    angular = [message.angular_velocity.x, message.angular_velocity.y,
               message.angular_velocity.z]
    acceleration = [message.linear_acceleration.x,
                    message.linear_acceleration.y,
                    message.linear_acceleration.z]
    orientation_covariance = list(message.orientation_covariance)
    angular_covariance = list(message.angular_velocity_covariance)
    acceleration_covariance = list(message.linear_acceleration_covariance)
    if not all(_finite(value) for value in ([stamp] + orientation + angular
                                            + acceleration + orientation_covariance
                                            + angular_covariance + acceleration_covariance)):
        return
    orientation_norm = math.sqrt(sum(value * value for value in orientation))
    emit("imu", {"topic": topic, "frame_id": message.header.frame_id,
                 "stamp_s": stamp, "orientation_xyzw": orientation,
                 "orientation_valid": (orientation_covariance[0] >= 0.0
                                        and orientation_norm > 1e-6),
                 "angular_velocity_rad_s": angular,
                 "angular_velocity_valid": angular_covariance[0] != -1.0,
                 "linear_acceleration_m_s2": acceleration,
                 "orientation_covariance": orientation_covariance,
                 "angular_velocity_covariance": angular_covariance,
                 "linear_acceleration_covariance": acceleration_covariance})


def odometry_received(message):
    # Retain original messages, so delayed map->odom TF can pair with the exact
    # odometry stamp. Never apply a latest transform to a newer odometry pose.
    now = monotonic()
    ros_now = rospy.Time.now().to_sec()
    stamp = message.header.stamp.to_sec()
    if (not _finite(stamp) or stamp <= 0.0 or not _finite(ros_now)
            or not 0.0 <= ros_now - stamp < LOCALIZATION_MAX_AGE_S):
        pending_odometry[:] = []
    else:
        if pending_odometry and (message.header.frame_id != pending_odometry[-1].header.frame_id
                                 or stamp < pending_odometry[-1].header.stamp.to_sec()):
            pending_odometry[:] = []
        pending_odometry.append(message)
        pending_odometry[:] = [item for item in pending_odometry[-LOCALIZATION_BUFFER_SIZE:]
                               if 0.0 <= ros_now - item.header.stamp.to_sec() < LOCALIZATION_MAX_AGE_S]
    if now - last_localization_emit[0] < LOCALIZATION_EMIT_PERIOD_S:
        return
    last_localization_emit[0] = now
    invalid = {"x": 0.0, "y": 0.0, "yaw_deg": 0.0, "age_s": 0.0,
               "frame": "map", "valid": False, "source": "hdl_graph_slam",
               "odom_stamp_s": stamp, "odom_frame": message.header.frame_id}
    if not pending_odometry:
        invalid["reason"] = "invalid_or_stale_odometry"
        emit("localization", invalid)
        return
    try:
        transform_time = transforms.getLatestCommonTime("map", message.header.frame_id)
        transform_stamp = transform_time.to_sec()
        transform_age = ros_now - transform_stamp
        invalid.update(transform_stamp_s=transform_stamp, transform_age_s=transform_age)
        if (not _finite(transform_age)
                or not -LOCALIZATION_FUTURE_TOLERANCE_S <= transform_age < 2.0):
            invalid["reason"] = "invalid_or_stale_map_transform"
            emit("localization", invalid)
            return
        candidates = [item for item in pending_odometry
                      if item.header.stamp.to_sec() <= transform_stamp]
        if not candidates:
            invalid["reason"] = "waiting_for_map_transform"
            emit("localization", invalid)
            return
        matched = candidates[-1]
        translation, rotation = transforms.lookupTransform("map", matched.header.frame_id,
                                                           matched.header.stamp)
        matrix = tf.transformations.quaternion_matrix(rotation)
        point = matched.pose.pose.position
        mapped = np.dot(matrix[:3, :3], [point.x, point.y, point.z]) + translation
        q = matched.pose.pose.orientation
        orientation = tf.transformations.quaternion_multiply(rotation, [q.x, q.y, q.z, q.w])
        yaw = math.degrees(tf.transformations.euler_from_quaternion(orientation)[2])
        age = rospy.Time.now().to_sec() - matched.header.stamp.to_sec()
        odom_pose_xyz = [point.x, point.y, point.z]
        odom_pose_quat = [q.x, q.y, q.z, q.w]
        map_pose_xyz = [float(mapped[0]), float(mapped[1]), float(mapped[2])]
        map_pose_quat = [float(value) for value in orientation]
        map_to_odom_xyz = [float(value) for value in translation]
        map_to_odom_quat = [float(value) for value in rotation]
        twist = matched.twist.twist
        odom_twist = {
            "linear_m_s": [twist.linear.x, twist.linear.y, twist.linear.z],
            "angular_rad_s": [twist.angular.x, twist.angular.y, twist.angular.z],
        }
    except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as error:
        invalid.update(reason="map_transform_unavailable", detail=str(error))
        emit("localization", invalid)
        return
    valid = (0.0 <= age < LOCALIZATION_MAX_AGE_S
             and all(_finite(value) for value in (mapped[0], mapped[1], yaw)))
    if not valid:
        invalid.update(reason="invalid_or_stale_odometry", age_s=max(0.0, age))
        emit("localization", invalid)
        return
    emit("localization", {"x": float(mapped[0]), "y": float(mapped[1]),
                          "yaw_deg": yaw, "age_s": age, "frame": "map",
                          "transform_age_raw_s": transform_age,
                          "transform_age_s": max(0.0, transform_age),
                          "odom_stamp_s": matched.header.stamp.to_sec(),
                          "odom_frame": matched.header.frame_id,
                          "odom_child_frame": matched.child_frame_id,
                          "odom_pose_xyz_m": odom_pose_xyz,
                          "odom_pose_quat_xyzw": odom_pose_quat,
                          "odom_twist": odom_twist,
                          "map_pose_xyz_m": map_pose_xyz,
                          "map_pose_quat_xyzw": map_pose_quat,
                          "map_to_odom_xyz_m": map_to_odom_xyz,
                          "map_to_odom_quat_xyzw": map_to_odom_quat,
                          "map_to_odom_lookup_stamp_s": matched.header.stamp.to_sec(),
                          "transform_stamp_s": transform_stamp,
                          "valid": True, "reason": "matched",
                          "source": "hdl_graph_slam"})


# ---------------------------------------------------------------------------
# 状态 / 执行 / 地图回调
# ---------------------------------------------------------------------------
def state_received(message):
    now = time.time()
    try:
        payload = json.loads(message.data)
    except (TypeError, ValueError):
        return
    latest_basic[0] = payload.get("basic")
    latest_vendor_state[0] = payload
    if now - last_state[0] >= 0.1:
        last_state[0] = now
        emit("state", payload)


def execution_received(message):
    try:
        report = json.loads(message.data)
    except (TypeError, ValueError):
        return
    latest_execution[0] = report
    # 机载侧深度帧龄（monotonic），上位机直接展示，避免跨主机时钟漂移
    if depth_time[0] > 0.0:
        report["host_ui_depth_age_s"] = round(monotonic() - depth_time[0], 3)
    else:
        report["host_ui_depth_age_s"] = None
    emit("execution", report)


# Map frames are large (~960x480 int8). zlib+base64+stdout flush in the ROS
# callback stalls subsequent /projected_map inserts. Keep only the latest
# lightly-copied frame and compress/emit on a daemon worker (Python 2.7).
_map_emit_lock = threading.Lock()
_map_emit_latest = [None]
_map_emit_busy = [False]


def _encode_map_payload(item):
    """Heavy path: compress occupancy bytes and build the stdout map dict."""
    payload = {
        "width": item["width"],
        "height": item["height"],
        "resolution": item["resolution"],
        "origin": item["origin"],
        "data": base64.b64encode(zlib.compress(item["raw"], 1)).decode("ascii"),
        "data_encoding": "zlib-int8-base64",
        "name": item["name"],
        "stamp": item["stamp"],
        "age_s": item["age_s"],
    }
    if "content_revision" in item:
        payload["content_revision"] = item["content_revision"]
    if "map_identity" in item:
        payload["map_identity"] = item["map_identity"]
    return payload


def _drain_map_emit():
    """Emit coalesced map frames until the latest slot is empty."""
    while True:
        with _map_emit_lock:
            item = _map_emit_latest[0]
            _map_emit_latest[0] = None
            if item is None:
                _map_emit_busy[0] = False
                return
        try:
            emit("map", _encode_map_payload(item))
        except Exception:
            # Never let a bad frame kill the worker; next map_received restarts it.
            with _map_emit_lock:
                if _map_emit_latest[0] is None:
                    _map_emit_busy[0] = False
                    return


def map_received(message):
    """ROS callback: copy grid + metadata only; queue emit off the callback."""
    info = message.info
    q = info.origin.orientation
    q_norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
    # Legacy octomap_server leaves the axis-aligned projected-map quaternion
    # at the ROS message default (all zero). Only this known topic permits it.
    if q_norm == 0.0 and globals().get("MAP_TOPIC") == "/projected_map":
        q.w = 1.0
        q_norm = 1.0
    if math.isnan(q_norm) or math.isinf(q_norm) or abs(q_norm - 1.0) > 1e-3:
        emit("runtime", {"component": "地图", "message":
             "OccupancyGrid origin quaternion 无效；拒绝此地图更新，避免用虚构朝向规划"})
        return
    yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                  1 - 2 * (q.y * q.y + q.z * q.z)))
    stamp = message.header.stamp.to_sec()
    age = rospy.Time.now().to_sec() - stamp
    # Copy out of the ROS message buffer before returning from the callback.
    item = {
        "width": info.width,
        "height": info.height,
        "resolution": info.resolution,
        "origin": [info.origin.position.x, info.origin.position.y, yaw],
        "raw": np.asarray(message.data, dtype=np.int8).tobytes(),
        "name": message.header.frame_id,
        "stamp": stamp,
        "age_s": age,
    }
    # Optional keyframe-rebuild publisher may set these params; ordinary
    # octomap frames leave them unset so host treats growth as non-correction.
    if rospy.has_param("/projected_map_content_revision"):
        try:
            item["content_revision"] = int(
                rospy.get_param("/projected_map_content_revision"))
        except (TypeError, ValueError):
            pass
    if rospy.has_param("/projected_map_identity"):
        item["map_identity"] = str(rospy.get_param("/projected_map_identity"))
    with _map_emit_lock:
        _map_emit_latest[0] = item  # drop older pending frames
        start_worker = not _map_emit_busy[0]
        if start_worker:
            _map_emit_busy[0] = True
    if start_worker:
        worker = threading.Thread(target=_drain_map_emit)
        worker.daemon = True
        worker.start()


# ---------------------------------------------------------------------------
# 控制命令（子线程执行，不阻塞主循环的 stdin/publish）
# ---------------------------------------------------------------------------
def _service_worker(action):
    service = {"prepare": "/airace/prepare", "disarm": "/airace/disarm",
               "reset_estop": "/airace/reset_estop"}[action]
    success = False
    message = ""
    try:
        legacy_reset = False
        if action == "reset_estop":
            code, detail, system = rospy.get_master().getSystemState()
            if code != 1 or not isinstance(system, (list, tuple)) or len(system) != 3:
                raise RuntimeError("Cannot verify bridge recovery services: %s" % detail)
            services = dict(system[2])
            if service not in services:
                if "/airace/claim" not in services:
                    raise RuntimeError("Bridge has no supported explicit recovery service")
                service = "/airace/claim"
                legacy_reset = True
        rospy.wait_for_service(service, timeout=SERVICE_WAIT_S)
        if legacy_reset:
            # Legacy claim is valid only after onsite recovery has already
            # restored a normal posture. Poll briefly so a just-finished
            # stand/lie transition or one slow execution frame does not fail.
            last_detail = "no state yet"
            for attempt in range(20):
                state = latest_vendor_state[0] or {}
                execution = latest_execution[0] or {}
                now = monotonic()
                received = state.get("received")
                execution_time = execution.get("received_monotonic")
                basic = state.get("basic")
                owner = (execution.get("control_session") or {}).get("paused_reason")
                state_age = (now - received
                             if isinstance(received, (int, float))
                             and not isinstance(received, bool) and _finite(received)
                             else None)
                exec_age = (now - execution_time
                            if isinstance(execution_time, (int, float))
                            and not isinstance(execution_time, bool) and _finite(execution_time)
                            else None)
                normal = (basic in (1, 6) and state_age is not None
                          and 0.0 <= state_age <= 0.3)
                owner_fresh = exec_age is not None and 0.0 <= exec_age <= 0.3
                if normal and owner_fresh and owner in ("", "estop"):
                    break
                last_detail = ("basic=%s owner=%r state_age=%s exec_age=%s"
                               % (basic, owner,
                                  None if state_age is None else round(state_age, 3),
                                  None if exec_age is None else round(exec_age, 3)))
                if attempt >= 19:
                    raise RuntimeError(
                        "Legacy recovery requires fresh basic=1/6 and host/estop ownership (%s)"
                        % last_detail)
                time.sleep(0.05)
        proxy = rospy.ServiceProxy(service, Trigger)
        response = proxy()
        success = bool(response.success)
        message = str(response.message)
    except Exception as error:  # 服务缺失/超时/异常都要回执，避免上位机干等
        success = False
        message = "%s 服务调用失败: %s" % (service, error)
    emit("control", {"action": action, "success": success, "message": message})


def _posture_worker(target, request_id):
    """站立/趴下：交给机载执行桥接服务（单一控制会话 + 持续心跳）。"""
    service = "/airace/stand" if target == "stand" else "/airace/lie"
    target_basic = POSTURE_TARGETS.get(target)
    if target_basic is None:
        emit("control", {"action": "posture", "target": target, "request_id": request_id,
                         "success": False,
                         "message": "姿态目标无效，必须是 stand 或 lie"})
        return
    try:
        rospy.wait_for_service(service, timeout=SERVICE_WAIT_S)
        response = rospy.ServiceProxy(service, Trigger)()
        success = bool(getattr(response, "success", False))
        message = str(getattr(response, "message", ""))
        if success:
            deadline = monotonic() + 3.0
            while monotonic() < deadline:
                if latest_basic[0] == target_basic:
                    break
                time.sleep(0.05)
            basic = latest_basic[0]
            if basic != target_basic:
                success = False
                message = "机载服务返回成功但 basic 未确认（当前 %s）" % basic
            else:
                message = message or "姿态已确认（basic=%s）" % basic
        emit("control", {"action": "posture", "target": target, "request_id": request_id,
                         "success": success, "basic": latest_basic[0],
                         "message": message})
    except Exception as error:
        emit("control", {"action": "posture", "target": target, "request_id": request_id,
                         "success": False, "basic": latest_basic[0],
                         "message": ("机载执行桥接未运行或姿态服务不可用：%s；"
                                     "先启动 lite2_live.py bridge" % error)})


def _estop_worker():
    """急停优先走机载桥接服务；服务不可用时直接发厂商急停兜底。"""
    try:
        rospy.wait_for_service("/airace/estop", timeout=1.0)
        response = rospy.ServiceProxy("/airace/estop", Trigger)()
        success = bool(getattr(response, "success", False))
        message = str(getattr(response, "message", ""))
    except Exception:
        try:
            for _ in range(3):
                _send_vendor(ESTOP_CODE)
                time.sleep(0.05)
            success = True
            message = "机载 estop 服务不可用，已直接发送厂商急停 0x21010C0E x3"
        except Exception as error:
            success = False
            message = "急停发送失败：%s；请立即使用物理急停/遥控器" % error
    emit("control", {"action": "estop", "success": success,
                     "message": message})


def _start_worker(target, *args):
    worker = threading.Thread(target=target, args=args)
    worker.daemon = True
    worker.start()


def handle_command(data):
    """处理一条 stdin JSON 命令；非法输入静默忽略（不拆链）。"""
    if not isinstance(data, dict):
        return
    action = data.get("action")
    if READ_ONLY and action != "ping":
        return
    if action:
        if action in ("mapping_start", "mapping_stop"):
            _start_worker(mapping_worker, action)
        elif action in ("prepare", "disarm", "reset_estop"):
            _start_worker(_service_worker, action)
        elif action == "posture":
            target = str(data.get("target", ""))
            request_id = str(data.get("request_id", ""))
            if _begin_command("posture"):
                _start_worker(_run_posture_guarded, target, request_id)
            else:
                emit("control", {"action": "posture", "target": target,
                                 "request_id": request_id,
                                 "success": False,
                                 "message": "机载端已有姿态/急停命令在执行"})
        elif action == "estop":
            if _begin_command("estop"):
                _start_worker(_run_estop_guarded)
            else:
                # 急停永远要尝试，不因窗口占用而丢弃（另起任务仍发一次）
                _start_worker(_estop_worker)
        elif action == "ping":
            emit("heartbeat", {"stamp": time.time()})
        return
    try:
        linear = float(data["linear"])
        angular = float(data["angular"])
    except (KeyError, TypeError, ValueError):
        return
    if math.isnan(linear) or math.isinf(linear) or math.isnan(angular) or math.isinf(angular):
        return
    command.linear.x = linear
    command.angular.z = angular
    last_command[0] = monotonic()


def _run_posture_guarded(target, request_id):
    try:
        _posture_worker(target, request_id)
    finally:
        _end_command()


def _run_estop_guarded():
    try:
        _estop_worker()
    finally:
        _end_command()


def control_stream_owner(guard):
    """Resolve the actual flock owner and verify the project process identity."""
    inode = os.fstat(guard.fileno()).st_ino
    with open('/proc/locks') as locks:
        for line in locks:
            fields = line.split()
            if len(fields) < 6 or fields[1] != 'FLOCK':
                continue
            if int(fields[5].split(':')[-1]) != inode:
                continue
            pid = int(fields[4])
            directory = '/proc/%d' % pid
            if pid == os.getpid() or os.stat(directory).st_uid != os.getuid():
                raise RuntimeError('Control stream lock owner identity mismatch')
            with open(directory + '/cmdline', 'rb') as command:
                arguments = command.read()
            if b'host_ui_stream' not in arguments or b'--read-only' in arguments:
                raise RuntimeError('Control lock is held by an unidentified process')
            return pid
    return None


def acquire_control_stream_lock(guard):
    """Replace the previous project stream, waiting for its process to exit."""
    import fcntl

    if LOCAL_SESSION:
        try:
            fcntl.flock(guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except (IOError, OSError):
            raise RuntimeError("已有控制流，请先由旧界面断开连接")
        return

    deadline = monotonic() + 6.0
    terminated = None
    while True:
        try:
            fcntl.flock(guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
            return
        except (IOError, OSError):
            owner = control_stream_owner(guard)
            if owner is not None and owner != terminated:
                try:
                    os.kill(owner, signal.SIGTERM)
                except OSError:
                    if control_stream_owner(guard) is not None:
                        raise
                terminated = owner
                emit('runtime', {'component': '控制会话',
                                 'message': '已结束旧数据进程 PID %d' % owner})
            if monotonic() >= deadline:
                raise RuntimeError('旧数据进程尚未退出，请检查机载进程状态')
            time.sleep(0.1)


def begin_control_connection():
    """独占控制 stream，在连接阶段建立待命心跳；只读连接无控制副作用。"""
    if READ_ONLY:
        return None
    guard = open("/tmp/airace_control_stream.lock", "a")
    try:
        acquire_control_stream_lock(guard)
    except Exception:
        guard.close()
        raise
    acquired = False
    try:
        if LOCAL_SESSION:
            code, message, system = rospy.get_master().getSystemState()
            if code != 1:
                raise RuntimeError("ROS master unavailable: %s" % message)
            publishers = dict(system[0])
            subscribers = dict(system[1])
            if publishers.get("/airace/cmd_vel"):
                raise RuntimeError("已有速度话题发布者，拒绝机载接管")
            if (not publishers.get("/airace/state")
                    or "/airace_vendor_bridge" not in subscribers.get("/airace/cmd_vel", [])):
                raise RuntimeError("旧版 ROS 执行桥未就绪")
        else:
            ensure_runtime()
        rospy.wait_for_service("/airace/acquire", timeout=5.0)
        result = rospy.ServiceProxy("/airace/acquire", Trigger)()
        if not result.success:
            # Keep telemetry and the explicit reset command reachable while the
            # bridge retains estop/release/takeover ownership across reconnects.
            emit("runtime", {"component": "控制会话", "message":
                 "控制仍锁存，已连接状态监控与恢复通道：%s" % result.message})
            return guard
        acquired = True
        emit("runtime", {"component": "控制会话", "message": str(result.message)})
        return guard
    except Exception:
        if acquired:
            end_control_connection(guard)
        else:
            guard.close()
        raise


def end_control_connection(guard):
    """退出时先清空运动再释放 stream 锁，常驻桥的待命心跳继续。"""
    if READ_ONLY or guard is None or guard.closed or _control_cleanup_started[0]:
        return
    _control_cleanup_started[0] = True
    result = []

    def detach():
        try:
            rospy.wait_for_service("/airace/detach", timeout=1.0)
            response = rospy.ServiceProxy("/airace/detach", Trigger)()
            result.append((bool(response.success), str(response.message)))
        except Exception as error:
            result.append((False, str(error)))
        finally:
            guard.close()

    worker = threading.Thread(target=detach)
    worker.daemon = True
    worker.start()
    worker.join(3.0)
    if not result or not result[0][0]:
        emit("runtime", {"component": "控制会话", "message":
             "断开时未确认运动解除使能（机载超时门禁仍生效）：%s" % (result[0][1] if result else "服务响应超时")})


# ---------------------------------------------------------------------------
# ROS 节点 / 主循环
# ---------------------------------------------------------------------------
rospy.init_node("airace_host_ui", anonymous=True, disable_signals=True)
control_guard = begin_control_connection()
# 初始化中途失败也应释放；正常退出后 guard.closed 使该回调成为空操作。
atexit.register(end_control_connection, control_guard)
transforms = tf.TransformListener()
publisher = None if READ_ONLY else rospy.Publisher("/airace/cmd_vel", Twist, queue_size=1)
depth_publisher = None if READ_ONLY else rospy.Publisher("/airace/depth_received", Float64, queue_size=1)

rospy.Subscriber("/airace/state", String, state_received, queue_size=1)
rospy.Subscriber("/airace/execution", String, execution_received, queue_size=1)
MAP_TOPIC = str(rospy.get_param("/host_ui/map_topic", "/projected_map"))
rospy.Subscriber(MAP_TOPIC, OccupancyGrid, map_received, queue_size=1)
rospy.Subscriber("/odom", Odometry, odometry_received, queue_size=1)
# Subscribe only to topics the ROS master currently identifies as sensor_msgs/Imu.
# Absence of a publisher is valid and leaves the host-side IMU diagnostics empty.
imu_subscribers = []
try:
    for imu_topic, imu_type in rospy.get_published_topics():
        if imu_type == "sensor_msgs/Imu":
            imu_subscribers.append(rospy.Subscriber(
                imu_topic, Imu,
                lambda message, topic=imu_topic: imu_received(message, topic),
                queue_size=10))
except Exception as error:
    emit("runtime", {"component": "IMU diagnostics",
                     "message": "IMU topic discovery failed: %s" % error})
rospy.Subscriber("/camera/color/image_raw", Image,
                 lambda message: image_received(message, "color"), queue_size=1,
                 buff_size=8 * 1024 * 1024, tcp_nodelay=True)
# 对齐深度（lite2_live 使用）与旧版 rect 深度都接受，只要有一个新鲜即可
rospy.Subscriber("/camera/aligned_depth_to_color/image_raw", Image,
                 lambda message: depth_image_received(message, "aligned"), queue_size=1,
                 buff_size=8 * 1024 * 1024, tcp_nodelay=True)
rospy.Subscriber("/camera/depth/image_rect_raw", Image,
                 lambda message: depth_image_received(message, "raw"), queue_size=1,
                 buff_size=8 * 1024 * 1024, tcp_nodelay=True)
rospy.Subscriber("/rslidar_points", PointCloud2, cloud_received, queue_size=1)
#: 板载/雷达温度（Float32），只用于健康展示
rospy.Subscriber("/temperature", Float32, temperature_received, queue_size=1)
#: 厂商原始上报（关节温度/角度/角速度），由 bridge 转成 hex 字符串
rospy.Subscriber("/airace/raw_packet", String, raw_packet_received, queue_size=20)

# 控制会话已 acquire、订阅已建立；雷达恢复在后台进行，失败不阻断待命心跳。
start_lidar_recovery()

try:
    emit("system", {"hostname": socket.gethostname(),
                    "python": platform.python_version(),
                    "rosdistro": os.environ.get("ROS_DISTRO", ""),
                    "ros_version": rospy.get_param("/rosversion", "")})
except Exception:
    pass
emit("ready", {})

command = Twist()
last_command = [monotonic()]
last_depth_publish = [0.0]
last_mapping_report = 0.0
try:
    while not rospy.is_shutdown():
        # 深度心跳：只有收到 0.5 s 内的新鲜深度帧才发布，断流立即停发
        now_mono = monotonic()
        if now_mono - last_mapping_report > 1.0:
            last_mapping_report = now_mono
            running = mapping_pid() is not None
            emit("mapping", {"state": "running" if running else "idle",
                             "message": "实时雷达建图" if running else "建图未运行"})
        if (not READ_ONLY and depth_time[0] > 0.0
                and now_mono - depth_time[0] <= DEPTH_FRESH_S
                and now_mono - last_depth_publish[0] >= DEPTH_PUBLISH_PERIOD_S):
            last_depth_publish[0] = now_mono
            depth_publisher.publish(Float64(data=float(now_mono)))
        readable, _, _ = select.select([sys.stdin], [], [], 0.04)
        if readable:
            line = sys.stdin.readline()
            if not line:
                break
            try:
                data = json.loads(line)
            except ValueError:
                continue
            handle_command(data)
        if not 0.0 <= monotonic() - last_command[0] <= 0.3:
            command = Twist()
        if not READ_ONLY:
            publisher.publish(command)
finally:
    if not READ_ONLY:
        publisher.publish(Twist())
    end_control_connection(control_guard)
    if _vendor_socket[0] is not None:
        try:
            _vendor_socket[0].close()
        except Exception:
            pass
    rospy.signal_shutdown("host UI disconnected")
