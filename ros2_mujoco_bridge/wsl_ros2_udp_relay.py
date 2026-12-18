#!/usr/bin/env python3
"""
WSL2 侧 ROS 2 <-> 127.0.0.1 双向 TCP 透明中继节点
================================================
为什么用单条 WSL2->Windows 双向 TCP 连接：
  • 在 WSL2 mirrored 网络模式下，WSL2 主动连接 Windows 127.0.0.1:55100 100% 必通，
    且通过同一条已建立的 TCP 连接双向回传力矩，不受 Windows->WSL2 入站 UDP 拦截影响。
协议（无粘包定长帧，TCP_NODELAY=1）：
  • WSL2 -> Windows (100 Hz): 18 个 float64 (144 字节) = [q(6), dq(6), f_ext(3), target(3)]
  • Windows -> WSL2 (实时):    6 个 float64 (48 字节)  = [tau(6)]
"""
from __future__ import annotations

import socket
import struct
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped, WrenchStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


WIN_HOST = "127.0.0.1"
TCP_PORT = 55100


def _recv_exact(sock: socket.socket, n: int) -> bytes | None:
    buf = bytearray()
    while len(buf) < n:
        try:
            chunk = sock.recv(n - len(buf))
        except socket.timeout:
            return b""
        except OSError:
            return None
        if not chunk:
            return None
        buf.extend(chunk)
    return bytes(buf)


class WslRos2TcpRelay(Node):
    def __init__(self):
        super().__init__("wsl_ros2_udp_relay")
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.state_lock = threading.Lock()
        self.sock_lock = threading.Lock()
        self.sock: socket.socket | None = None
        self._first_tau_logged = False

        self.q = [-1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]
        self.dq = [0.0] * 6
        self.f_ext = [0.0, 0.0, 0.0]
        self.target = [-0.134, 0.492, 0.488]

        # 订阅 WSL2 ROS 2 状态（收到 /ur5e/joint_states 立即发送，消除额外定时器相位延迟）
        self.create_subscription(JointState, "/ur5e/joint_states", self._cb_js, qos)
        self.create_subscription(WrenchStamped, "/ur5e/ee_wrench", self._cb_wrench, qos)
        self.create_subscription(PoseStamped, "/ur5e/target_pose", self._cb_target, qos)

        # 发布力矩指令到 WSL2 ROS 2
        self.pub_torque = self.create_publisher(Float64MultiArray, "/ur5e/torque_cmd", qos)

        # 后台线程维护连接并接收 Windows 发来的力矩
        self._running = True
        self._conn_thread = threading.Thread(target=self._conn_and_rx_loop, daemon=True)
        self._conn_thread.start()

        self.get_logger().info(
            f"WSL2 ROS2<->TCP 双向透传桥已启动，等待连接 Windows {WIN_HOST}:{TCP_PORT} ..."
        )

    def _cb_js(self, msg: JointState) -> None:
        if len(msg.position) >= 6 and len(msg.velocity) >= 6:
            with self.state_lock:
                self.q = list(msg.position[:6])
                self.dq = list(msg.velocity[:6])
            self._tx_timer()

    def _cb_wrench(self, msg: WrenchStamped) -> None:
        with self.state_lock:
            self.f_ext = [msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z]

    def _cb_target(self, msg: PoseStamped) -> None:
        with self.state_lock:
            self.target = [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]

    def _close_sock(self) -> None:
        with self.sock_lock:
            if self.sock is not None:
                try:
                    self.sock.close()
                except OSError:
                    pass
                self.sock = None

    def _tx_timer(self) -> None:
        with self.sock_lock:
            s = self.sock
        if s is None:
            return
        with self.state_lock:
            pkt = struct.pack("<18d", *(self.q + self.dq + self.f_ext + self.target))
        try:
            s.sendall(pkt)
        except OSError:
            self._close_sock()

    def _conn_and_rx_loop(self) -> None:
        while self._running and rclpy.ok():
            # 1. 连接 Windows MATLAB TCP Server
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            s.settimeout(1.0)
            try:
                s.connect((WIN_HOST, TCP_PORT))
            except OSError:
                s.close()
                time.sleep(0.3)
                continue

            s.settimeout(0.2)
            with self.sock_lock:
                self.sock = s
            self._first_tau_logged = False
            self.get_logger().info(f"已连上 Windows MATLAB 透传服务端 ({WIN_HOST}:{TCP_PORT})！")

            # 2. 持续接收 48 字节力矩帧并发布 /ur5e/torque_cmd
            while self._running and rclpy.ok():
                data = _recv_exact(s, 48)
                if data is None:
                    self.get_logger().info("Windows MATLAB 连接已断开，等待重连...")
                    break
                if len(data) == 0:
                    continue
                tau = struct.unpack("<6d", data)
                msg = Float64MultiArray()
                msg.data = list(tau)
                self.pub_torque.publish(msg)
                if not self._first_tau_logged:
                    self._first_tau_logged = True
                    self.get_logger().info(
                        f"已收到 Simulink 首帧力矩指令并下发 MuJoCo: tau=[{tau[0]:.2f}, {tau[1]:.2f}, {tau[2]:.2f}, ...]"
                    )

            self._close_sock()

    def stop(self) -> None:
        self._running = False
        self._close_sock()


def main() -> None:
    rclpy.init()
    node = WslRos2TcpRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
