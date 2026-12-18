#!/usr/bin/env python3
"""
外部推力注入工具（用于定量、可重复地测试导纳柔顺退让与回弹）
==============================================================
用法示例：
  # 立即向 +X 方向施加 15 N 推力，持续 2.0 秒，然后撤力观察回弹
  python3 disturbance_injector.py --fx 15 --duration 2.0

  # 向 -Z 方向施加 20 N 半正弦平滑推力，持续 1.5 秒
  python3 disturbance_injector.py --fz -20 --duration 1.5 --shape half_sine
"""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import WrenchStamped


def main() -> None:
    parser = argparse.ArgumentParser(description="Inject repeatable external push wrench to UR5e EE")
    parser.add_argument("--fx", type=float, default=15.0, help="X 方向推力 (N)")
    parser.add_argument("--fy", type=float, default=0.0, help="Y 方向推力 (N)")
    parser.add_argument("--fz", type=float, default=0.0, help="Z 方向推力 (N)")
    parser.add_argument("--duration", type=float, default=2.0, help="推力持续时间 (s)")
    parser.add_argument("--shape", choices=["step", "half_sine"], default="step", help="波形")
    parser.add_argument("--hz", type=float, default=50.0, help="发布频率 (Hz)")
    args = parser.parse_args()

    rclpy.init()
    node = Node("disturbance_injector")
    pub = node.create_publisher(WrenchStamped, "/ur5e/disturbance_wrench", 10)

    node.get_logger().info(
        f"开始施加外部推力: F=({args.fx}, {args.fy}, {args.fz}) N, "
        f"持续 {args.duration} s, 波形={args.shape}"
    )

    t0 = time.monotonic()
    dt = 1.0 / args.hz
    try:
        while True:
            t = time.monotonic() - t0
            if t > args.duration:
                break
            scale = math.sin(math.pi * t / args.duration) if args.shape == "half_sine" else 1.0
            msg = WrenchStamped()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = "world"
            msg.wrench.force.x = args.fx * scale
            msg.wrench.force.y = args.fy * scale
            msg.wrench.force.z = args.fz * scale
            pub.publish(msg)
            time.sleep(dt)

        # 撤力：显式发 5 帧零力矩确保清零
        zero = WrenchStamped()
        zero.header.frame_id = "world"
        for _ in range(5):
            zero.header.stamp = node.get_clock().now().to_msg()
            pub.publish(zero)
            time.sleep(0.02)
        node.get_logger().info("推力已撤销，观察末端柔顺回弹。")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
