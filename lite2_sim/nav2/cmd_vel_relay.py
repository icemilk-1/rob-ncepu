"""In-container relay: Nav2 cmd_vel -> Unix socket; goals -> NavigateToPose.

Runs inside the network-isolated Nav2 Humble container (see
docs/design/nav2_shadow_track.md §5). The socket file lives on the single
writable bind mount (/field/export); the host adapter (lite2_sim/onboard/
nav2_suggestion.py) connects to it.

Protocol: newline-delimited JSON.
  host -> relay: {"type":"goal","x":..,"y":..,"yaw":..} | {"type":"cancel"}
  relay -> host: {"type":"cmd_vel","seq":N,"stamp":monotonic,
                  "linear":vx,"angular":wz} | {"type":"result","status":...}
"""
from __future__ import annotations

import errno
import json
import math
import os
import queue
import socket
import socketserver
import struct
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node

SOCKET_ENV = "AIRACE_NAV2_EXPORT_SOCK"
DEFAULT_SOCKET = "/field/export/airace-nav2.sock"
TOPIC_ENV = "AIRACE_NAV2_CMD_VEL_TOPIC"
# 默认 cmd_vel 是 stock nav2_bringup 里 smoother 之后的**最终 mux**（探针实测）。
# 要避开 mux 应在 S0 前改订控制器自身输出 cmd_vel_nav（pre-smoother，代价是
# 失去 smoother 斜坡，仅剩 execution_guard 加速度限制），并用
# ros2 topic info -v 确认发布者唯一。本注释不代表已避开 mux。
DEFAULT_TOPIC = "cmd_vel"
STATUS_NAMES = {0: "STATUS_UNKNOWN", 1: "STATUS_ACCEPTED", 2: "STATUS_EXECUTING",
                3: "STATUS_CANCELING", 4: "STATUS_SUCCEEDED",
                5: "STATUS_CANCELED", 6: "STATUS_ABORTED"}
ALLOWED_UIDS_ENV = "AIRACE_NAV2_ALLOWED_UIDS"
DEFAULT_ALLOWED_UIDS = "0,1000"


def quaternion_from_yaw(yaw: float):
    half = 0.5 * float(yaw)
    return 0.0, 0.0, math.sin(half), math.cos(half)


def peer_credentials(sock):
    """Return (pid, uid, gid) of the Unix-socket peer, or None when unavailable."""
    try:
        raw = sock.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED,
                              struct.calcsize("3i"))
        return struct.unpack("3i", raw)
    except (AttributeError, OSError):
        return None


class ClientWriter(object):
    """Per-client sender thread: serializes NDJSON writes, never blocks rclpy.

    cmd_vel 帧走 drop-oldest 的宽队列；result/cancel 帧走独立窄道，
    避免 goal_rejected/cancel_requested 被高频 cmd_vel 挤掉（P14）。
    """

    def __init__(self, sock):
        self.sock = sock
        self.queue = queue.Queue(maxsize=64)
        self.control_queue = queue.Queue(maxsize=8)
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, name="relay-client-writer",
                                       daemon=True)
        self.thread.start()

    def send(self, data: bytes) -> None:
        if self.stop_event.is_set():
            return
        try:
            self.queue.put_nowait(data)
        except queue.Full:
            try:
                self.queue.get_nowait()
            except queue.Empty:
                pass
            try:
                self.queue.put_nowait(data)
            except queue.Full:
                pass

    def send_control(self, data: bytes) -> None:
        if self.stop_event.is_set():
            return
        try:
            self.control_queue.put_nowait(data)
        except queue.Full:
            # 控制帧（目标结果/取消）宁可断开重连，也不能静默丢弃。
            self.close()

    def _run(self) -> None:
        while not self.stop_event.is_set():
            data = None
            try:
                data = self.control_queue.get_nowait()
            except queue.Empty:
                try:
                    data = self.queue.get(timeout=0.5)
                except queue.Empty:
                    continue
            if data is None:
                break
            try:
                self.sock.sendall(data)
            except OSError:
                break
        try:
            self.sock.close()
        except OSError:
            pass

    def close(self) -> None:
        self.stop_event.set()
        try:
            self.queue.put_nowait(None)
        except queue.Full:
            # 队列满时 put 被吞会令 writer 永不退出（P15）：直接关 socket 打断 sendall。
            try:
                self.sock.close()
            except OSError:
                pass


class RelayServer(socketserver.ThreadingTCPServer):
    address_family = socket.AF_UNIX
    allow_reuse_address = True
    daemon_threads = True


class RelayHandler(socketserver.StreamRequestHandler):
    def handle(self) -> None:
        node: "CmdVelRelay" = self.server.relay_node  # type: ignore[attr-defined]
        credentials = peer_credentials(self.request)
        if not node.peer_allowed(credentials):
            return
        writer = node.attach(self.request)
        try:
            while not node.stopping:
                line = self.rfile.readline()
                if not line:
                    break
                try:
                    message = json.loads(line.decode("utf-8"))
                except (UnicodeDecodeError, ValueError):
                    continue
                kind = message.get("type") if isinstance(message, dict) else None
                if kind == "goal":
                    node.handle_goal(message)
                elif kind == "cancel":
                    node.handle_cancel()
        except OSError:
            pass
        finally:
            node.detach(self.request)


class CmdVelRelay(Node):
    def __init__(self) -> None:
        super().__init__("airace_nav2_cmd_vel_relay")
        self.stopping = False
        # 注意：不要使用 _clients/_services/_subscriptions 等 rclpy Node 内部名，
        # 否则 executor 会把我们的 socket 当成 service client 遍历并崩溃。
        self._relay_writers = {}
        self._relay_lock = threading.Lock()
        self._goal_lock = threading.Lock()
        self.allowed_uids = set()
        for item in os.environ.get(ALLOWED_UIDS_ENV, DEFAULT_ALLOWED_UIDS).split(","):
            item = item.strip()
            if item:
                try:
                    self.allowed_uids.add(int(item))
                except ValueError:
                    pass
        if not self.allowed_uids:
            raise RuntimeError(
                "%s parses empty; refusing to start with no allowed unix uids"
                % ALLOWED_UIDS_ENV)
        self._seq = 0
        # 观测计数：用来证明 relay 在 MPPI 非零帧期间已订阅并能捕获非零速度
        # （2026-11-22 现场请求；不改协议，只写 relay 日志）。
        self._frames = 0
        self._nonzero_frames = 0
        self._max_linear = 0.0
        self._max_angular = 0.0
        self._last_stats_s = 0.0
        self._action = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._goal_handle = None
        # 默认订阅 final mux `cmd_vel`（stock bringup 中 smoother 之后的话题），
        # 保证回放联调可用；S0 接运动前应改订 pre-smoother 的控制器输出
        # `cmd_vel_nav` 并用 ros2 topic info -v 证明发布者唯一（代价：失去
        # smoother 斜坡，仅剩 execution_guard 加速度限制）。部署端用
        # AIRACE_NAV2_CMD_VEL_TOPIC 覆盖。
        self._cmd_vel_topic = os.environ.get(TOPIC_ENV, DEFAULT_TOPIC)
        self.create_subscription(Twist, self._cmd_vel_topic, self._on_cmd_vel, 10)

        path = os.environ.get(SOCKET_ENV, DEFAULT_SOCKET)
        directory = os.path.dirname(path)
        if directory:
            os.makedirs(directory, exist_ok=True)
        # 单实例保护：若已有 relay 在该路径监听，拒绝启动而不是删掉它的 socket。
        # 只有"确定无人监听"的错误才允许清理陈旧文件；权限/超时等一律拒绝启动，
        # 避免把活实例删掉反而制造分裂。AIRACE_NAV2_FORCE_START=1 为显式逃生口。
        if os.path.exists(path):
            probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            try:
                probe.settimeout(0.2)
                probe.connect(path)
            except (ConnectionRefusedError, FileNotFoundError, NotADirectoryError):
                pass  # 陈旧 socket / 已被清理：可安全重建
            except OSError as error:
                errno_value = getattr(error, "errno", None)
                if errno_value not in (errno.ENOTSOCK, errno.EINVAL):
                    if os.environ.get("AIRACE_NAV2_FORCE_START") == "1":
                        self.get_logger().warning(
                            "relay socket probe failed (errno=%s); forced start"
                            % errno_value)
                    else:
                        raise RuntimeError(
                            "cannot verify relay socket %s (errno=%s); "
                            "refusing to start" % (path, errno_value))
            else:
                # 已有监听者：默认拒绝；僵尸 relay（accept 但服务线程已死）
                # 用显式逃生口接管，并 warn 记录。
                if os.environ.get("AIRACE_NAV2_FORCE_START") == "1":
                    self.get_logger().warning(
                        "forced start over a live listener on %s" % path)
                else:
                    raise RuntimeError(
                        "another relay is already listening on %s" % path)
            finally:
                try:
                    probe.close()
                except OSError:
                    pass
        try:
            os.unlink(path)
        except FileNotFoundError:
            pass
        except OSError as error:
            raise RuntimeError(
                "cannot remove stale relay socket %s (errno=%s)"
                % (path, getattr(error, "errno", None)))
        self._server = RelayServer(path, RelayHandler)
        self._server.relay_node = self  # type: ignore[attr-defined]
        # 容器以 root 运行、主机适配器以 ysc 运行：套接字必须允许跨用户连接。
        # 目录仅存在于本机 tmpfs，且仅影子阶段使用；接入运动前需收紧到固定 uid。
        os.chmod(path, 0o666)
        threading.Thread(target=self._server.serve_forever,
                         name="relay-accept", daemon=True).start()
        self.get_logger().info("relay listening on %s" % path)

    # ------------------------------------------------------------------ 输出
    def peer_allowed(self, credentials) -> bool:
        if credentials is None:
            return True  # 无法取 peercred（非 Linux）时保持可用，记录在启动日志
        _pid, uid, _gid = credentials
        if uid in self.allowed_uids:
            return True
        self.get_logger().warning(
            "rejecting relay client uid=%d (allowed=%s)" % (uid, sorted(self.allowed_uids)))
        return False

    def _broadcast(self, payload: dict, control: bool = False) -> None:
        data = (json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8")
        with self._relay_lock:
            writers = list(self._relay_writers.values())
        for writer in writers:
            if control:
                writer.send_control(data)
            else:
                writer.send(data)

    def broadcast(self, payload: dict) -> None:
        self._broadcast(payload, control=False)

    def broadcast_control(self, payload: dict) -> None:
        self._broadcast(payload, control=True)

    def _on_cmd_vel(self, message: Twist) -> None:
        self._seq += 1
        linear = float(message.linear.x)
        angular = float(message.angular.z)
        self._frames += 1
        if abs(linear) > 1e-9 or abs(angular) > 1e-9:
            self._nonzero_frames += 1
        self._max_linear = max(self._max_linear, abs(linear))
        self._max_angular = max(self._max_angular, abs(angular))
        now = time.monotonic()
        if now - self._last_stats_s >= 5.0:
            self._last_stats_s = now
            self.get_logger().info(
                "cmd_vel stats: frames=%d nonzero=%d max_linear=%.4f max_abs_wz=%.4f topic=%s"
                % (self._frames, self._nonzero_frames, self._max_linear,
                   self._max_angular, self._cmd_vel_topic))
        self.broadcast({"type": "cmd_vel", "seq": self._seq,
                        "stamp": now,
                        "topic": self._cmd_vel_topic,
                        "linear": linear,
                        "angular": angular})

    # ------------------------------------------------------------------ 客户端
    def attach(self, client):
        writer = ClientWriter(client)
        with self._relay_lock:
            self._relay_writers[client] = writer
        return writer

    def detach(self, client) -> None:
        with self._relay_lock:
            writer = self._relay_writers.pop(client, None)
        if writer is not None:
            writer.close()

    # ------------------------------------------------------------------ 动作
    def handle_goal(self, message: dict) -> None:
        # P7 入口校验：x/y 必须存在且有限，yaw 可选但必须有限。
        # 缺字段曾静默落原点，NaN/inf 曾直接进入 PoseStamped。
        try:
            x = float(message.get("x"))
            y = float(message.get("y"))
            yaw = float(message.get("yaw", 0.0) or 0.0)
        except (TypeError, ValueError):
            self.broadcast_control({"type": "result", "status": "goal_invalid"})
            return
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
            self.broadcast_control({"type": "result", "status": "goal_invalid"})
            return
        if not self._action.wait_for_server(timeout_sec=2.0):
            self.broadcast_control({"type": "result", "status": "action_server_unavailable"})
            return
        with self._goal_lock:
            previous = self._goal_handle
        if previous is not None:
            # 新目标取代旧目标：先请求取消，再发新目标。
            previous.cancel_goal_async()
        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        goal.pose = pose
        future = self._action.send_goal_async(goal)
        future.add_done_callback(self._goal_response)

    def _goal_response(self, future) -> None:
        try:
            handle = future.result()
        except Exception:  # noqa: BLE001 - 动作句柄异常必须回落成可诊断结果
            self.broadcast_control({"type": "result", "status": "goal_response_error"})
            return
        if handle is None or not handle.accepted:
            self.broadcast_control({"type": "result", "status": "goal_rejected"})
            return
        with self._goal_lock:
            self._goal_handle = handle
        # 结果回调绑定本句柄身份：旧目标的迟到 result 不得清掉新目标句柄。
        handle.get_result_async().add_done_callback(
            lambda result_future, goal_handle=handle: self._goal_result(
                result_future, goal_handle))

    def _goal_result(self, future, goal_handle) -> None:
        try:
            status = future.result().status
        except Exception:  # noqa: BLE001 - 结果读取异常也要让主机看到
            status = "result_error"
        status_name = STATUS_NAMES.get(status, str(status)) if isinstance(status, int) \
            else str(status)
        with self._goal_lock:
            if self._goal_handle is goal_handle:
                self._goal_handle = None
        self.broadcast_control({"type": "result", "status": status_name})

    def handle_cancel(self) -> None:
        with self._goal_lock:
            handle = self._goal_handle
        if handle is None:
            self.broadcast_control({"type": "result", "status": "no_active_goal"})
            return
        handle.cancel_goal_async()
        self.broadcast_control({"type": "result", "status": "cancel_requested"})

    def shutdown(self) -> None:
        self.stopping = True
        self._server.shutdown()
        self._server.server_close()


def main() -> None:
    rclpy.init(args=sys.argv[1:])
    node = CmdVelRelay()
    try:
        rclpy.spin(node)
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()