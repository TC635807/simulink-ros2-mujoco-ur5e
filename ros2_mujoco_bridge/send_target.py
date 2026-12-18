#!/usr/bin/env python3
"""
运行中动态发送目标点交互控制台 (ROS 2 -> Simulink & MuJoCo)
=============================================================
支持命令：
  x y z             : 发送新目标坐标 (米)，例如: -0.10 0.55 0.45
  home              : 回到初始位姿 (-0.134, 0.492, 0.488)
  circle [R] [w]    : 开启后台动态画圆 (默认半径 0.08m, 角速度 0.8 rad/s)
  stop              : 停止画圆，保持当前位置
  push [fx] [dur]   : 施加 +X 方向外部推力测试柔顺退让与回弹 (默认 15N, 2.0s)
  reset             : 调用 /sim/reset 复位 MuJoCo 机械臂
  quit              : 退出控制台
"""
from __future__ import annotations

import math
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, WrenchStamped
from std_srvs.srv import Trigger


HOME_POS = (-0.134, 0.492, 0.488)


class TargetCommander(Node):
    def __init__(self):
        super().__init__("ur5e_target_commander")
        self.pub_target = self.create_publisher(PoseStamped, "/ur5e/target_pose", 10)
        self.pub_wrench = self.create_publisher(WrenchStamped, "/ur5e/disturbance_wrench", 10)
        self.cli_reset = self.create_client(Trigger, "/sim/reset")

        self.circle_running = False
        self.circle_thread: threading.Thread | None = None

    def send_target(self, x: float, y: float, z: float) -> None:
        # 简单工作空间安全限幅，防止误输离谱坐标
        z = max(0.12, min(0.85, z))
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "world"
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = float(z)
        msg.pose.orientation.w = 1.0
        for _ in range(3):
            self.pub_target.publish(msg)
            time.sleep(0.01)

    def start_circle(self, radius: float = 0.08, omega: float = 0.8) -> None:
        self.stop_circle()
        self.circle_running = True

        def _loop():
            t0 = time.monotonic()
            cx, cy, cz = HOME_POS
            while self.circle_running and rclpy.ok():
                t = time.monotonic() - t0
                x = cx + radius * math.cos(omega * t)
                y = cy + radius * math.sin(omega * t)
                msg = PoseStamped()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = "world"
                msg.pose.position.x = x
                msg.pose.position.y = y
                msg.pose.position.z = cz
                msg.pose.orientation.w = 1.0
                self.pub_target.publish(msg)
                time.sleep(0.02)

        self.circle_thread = threading.Thread(target=_loop, daemon=True)
        self.circle_thread.start()

    def stop_circle(self) -> None:
        self.circle_running = False
        if self.circle_thread is not None:
            self.circle_thread.join(timeout=0.3)
            self.circle_thread = None

    def inject_push(self, fx: float = 15.0, duration: float = 2.0) -> None:
        def _push():
            t0 = time.monotonic()
            while (time.monotonic() - t0) <= duration and rclpy.ok():
                msg = WrenchStamped()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = "world"
                msg.wrench.force.x = float(fx)
                self.pub_wrench.publish(msg)
                time.sleep(0.02)
            zero = WrenchStamped()
            zero.header.frame_id = "world"
            for _ in range(5):
                zero.header.stamp = self.get_clock().now().to_msg()
                self.pub_wrench.publish(zero)
                time.sleep(0.02)
            print("\n[推力结束] 外力已撤销，观察柔顺回弹。\n> ", end="", flush=True)

        threading.Thread(target=_push, daemon=True).start()

    def call_reset(self) -> None:
        if not self.cli_reset.wait_for_service(timeout_sec=1.5):
            print("[警告] 未连接到 /sim/reset 服务，请确认 MuJoCo 节点已启动。")
            return
        fut = self.cli_reset.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)
        print("[复位完成] 机械臂已回到 home 位姿。")


def main() -> None:
    rclpy.init()
    node = TargetCommander()

    print("=" * 64)
    print("  UR5e 动态目标点与外力交互控制台 (ROS 2)")
    print("  输入示例:")
    print("    -0.05 0.55 0.45   -> 发送目标坐标 (x y z，单位: m)")
    print("    home              -> 回到初始点 (-0.134, 0.492, 0.488)")
    print("    circle            -> 动态水平画圆 (可带参数: circle 0.08 0.8)")
    print("    stop              -> 停止画圆")
    print("    push 15 2.0       -> 施加 +X 15N 推力持续 2.0s")
    print("    reset             -> 复位 MuJoCo 机械臂")
    print("    quit              -> 退出")
    print("=" * 64)

    # 先发一次 home 目标让绿色球与 Simulink 对齐
    node.send_target(*HOME_POS)

    try:
        while rclpy.ok():
            raw = input("> ").strip()
            if not raw:
                continue
            parts = raw.split()
            cmd = parts[0].lower()

            if cmd in ("quit", "exit", "q"):
                break
            elif cmd == "home":
                node.stop_circle()
                node.send_target(*HOME_POS)
                print(f"[目标已发送] HOME = {HOME_POS}")
            elif cmd == "circle":
                r = float(parts[1]) if len(parts) >= 2 else 0.08
                w = float(parts[2]) if len(parts) >= 3 else 0.8
                node.start_circle(r, w)
                print(f"[画圆已开启] R={r} m, omega={w} rad/s（输入 stop 或新坐标可切换）")
            elif cmd == "stop":
                node.stop_circle()
                print("[已停止画圆]")
            elif cmd == "push":
                fx = float(parts[1]) if len(parts) >= 2 else 15.0
                dur = float(parts[2]) if len(parts) >= 3 else 2.0
                node.inject_push(fx, dur)
                print(f"[推力注入] F_x = {fx} N, 持续 {dur} s...")
            elif cmd == "reset":
                node.stop_circle()
                node.call_reset()
                node.send_target(*HOME_POS)
            elif len(parts) == 3:
                try:
                    x, y, z = float(parts[0]), float(parts[1]), float(parts[2])
                    node.stop_circle()
                    node.send_target(x, y, z)
                    print(f"[目标已发送] x={x:.3f}, y={y:.3f}, z={z:.3f} m")
                except ValueError:
                    print("[格式错误] 请输入 3 个数字 (如 -0.05 0.55 0.45) 或命令 home/circle/push/reset")
            else:
                print("[未知命令] 请输入 x y z 或 home / circle / stop / push / reset / quit")
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.stop_circle()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
