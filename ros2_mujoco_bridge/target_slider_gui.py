#!/usr/bin/env python3
"""
UR5e 动态目标点与外力滑块控制面板 (Tkinter + ROS 2)
===================================================
功能：
  • 拖动 X / Y / Z 滑块实时发布 /ur5e/target_pose，MuJoCo 绿色目标球与 Simulink 机械臂实时跟随
  • 一键「自动画圆 / 停止画圆」「回 Home 点」「复位 MuJoCo」
  • 可调外部推力滑块 + 一键「施加 2s 推力」，随时测试导纳柔顺退让与回弹
"""
from __future__ import annotations

import math
import threading
import time
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, WrenchStamped
from std_srvs.srv import Trigger


HOME_POS = (-0.134, 0.492, 0.488)


class SliderTargetNode(Node):
    def __init__(self):
        super().__init__("ur5e_target_slider_gui")
        self.pub_target = self.create_publisher(PoseStamped, "/ur5e/target_pose", 10)
        self.pub_wrench = self.create_publisher(WrenchStamped, "/ur5e/disturbance_wrench", 10)
        self.cli_reset = self.create_client(Trigger, "/sim/reset")

    def publish_target(self, x: float, y: float, z: float) -> None:
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "world"
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = float(z)
        msg.pose.orientation.w = 1.0
        self.pub_target.publish(msg)

    def publish_wrench(self, fx: float, fy: float = 0.0, fz: float = 0.0) -> None:
        msg = WrenchStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "world"
        msg.wrench.force.x = float(fx)
        msg.wrench.force.y = float(fy)
        msg.wrench.force.z = float(fz)
        self.pub_wrench.publish(msg)

    def reset_sim(self) -> None:
        if self.cli_reset.wait_for_service(timeout_sec=1.0):
            self.cli_reset.call_async(Trigger.Request())


class TargetSliderApp:
    def __init__(self, root: tk.Tk, node: SliderTargetNode):
        self.root = root
        self.node = node
        self.root.title("UR5e 目标点与柔顺推力滑块面板 (ROS 2)")
        self.root.geometry("460x430")
        self.root.resizable(False, False)

        self.circle_active = False
        self.circle_t0 = 0.0
        self.push_active = False

        self.var_x = tk.DoubleVar(value=HOME_POS[0])
        self.var_y = tk.DoubleVar(value=HOME_POS[1])
        self.var_z = tk.DoubleVar(value=HOME_POS[2])
        self.var_fx = tk.DoubleVar(value=15.0)
        self.var_status = tk.StringVar(value="就绪：拖动滑块即可实时移动目标点")

        self._build_ui()
        # 25 Hz 定时刷新（持续发布当前滑块目标或画圆轨迹，保证绿色球与 Simulink 始终同步）
        self._tick()

    def _build_ui(self) -> None:
        pad = {"padx": 14, "pady": 6}

        frm_pos = ttk.LabelFrame(self.root, text=" 末端目标位置 x_ref (米，拖动实时生效) ", padding=10)
        frm_pos.pack(fill="x", **pad)

        self._add_slider(frm_pos, "X (m):", self.var_x, -0.45, 0.35, 0)
        self._add_slider(frm_pos, "Y (m):", self.var_y,  0.20, 0.75, 1)
        self._add_slider(frm_pos, "Z (m):", self.var_z,  0.15, 0.75, 2)

        frm_btn = ttk.Frame(self.root)
        frm_btn.pack(fill="x", **pad)

        ttk.Button(frm_btn, text="回 Home 点", command=self.on_home).pack(side="left", expand=True, fill="x", padx=4)
        self.btn_circle = ttk.Button(frm_btn, text="开始自动画圆", command=self.on_toggle_circle)
        self.btn_circle.pack(side="left", expand=True, fill="x", padx=4)
        ttk.Button(frm_btn, text="复位 MuJoCo", command=self.on_reset).pack(side="left", expand=True, fill="x", padx=4)

        frm_push = ttk.LabelFrame(self.root, text=" 外部推力注入 (测试导纳柔顺退让与回弹) ", padding=10)
        frm_push.pack(fill="x", **pad)

        self._add_slider(frm_push, "Fx (N):", self.var_fx, -30.0, 30.0, 0)
        ttk.Button(frm_push, text="施加 2.0 秒外部推力脉冲", command=self.on_push).grid(
            row=1, column=0, columnspan=3, sticky="ew", pady=(8, 0)
        )

        lbl = ttk.Label(self.root, textvariable=self.var_status, foreground="#0b5394")
        lbl.pack(fill="x", padx=16, pady=(6, 4))

    def _add_slider(self, parent, label: str, var: tk.DoubleVar, vmin: float, vmax: float, row: int) -> None:
        ttk.Label(parent, text=label, width=8).grid(row=row, column=0, sticky="w", pady=4)
        val_lbl = ttk.Label(parent, text=f"{var.get():.3f}", width=7)
        val_lbl.grid(row=row, column=2, sticky="e", padx=(6, 0))

        def _on_move(_v):
            val_lbl.config(text=f"{var.get():.3f}")

        scale = ttk.Scale(parent, from_=vmin, to=vmax, orient="horizontal", variable=var, command=_on_move)
        scale.grid(row=row, column=1, sticky="ew", padx=6)
        parent.columnconfigure(1, weight=1)
        # 绑定变量变化，保证自动画圆/回 Home 时右侧读数同步刷新
        var.trace_add("write", lambda *_: val_lbl.config(text=f"{var.get():.3f}"))

    def on_home(self) -> None:
        self.circle_active = False
        self.btn_circle.config(text="开始自动画圆")
        self.var_x.set(HOME_POS[0])
        self.var_y.set(HOME_POS[1])
        self.var_z.set(HOME_POS[2])
        self.var_status.set("已回到 Home 目标点 (-0.134, 0.492, 0.488)")

    def on_toggle_circle(self) -> None:
        self.circle_active = not self.circle_active
        if self.circle_active:
            self.circle_t0 = time.monotonic()
            self.btn_circle.config(text="停止画圆")
            self.var_status.set("自动画圆中 (R=0.08m, ω=0.8rad/s)...")
        else:
            self.btn_circle.config(text="开始自动画圆")
            self.var_status.set("已停止画圆，可拖动滑块定点控制")

    def on_reset(self) -> None:
        self.on_home()
        self.node.reset_sim()
        self.var_status.set("已发送 /sim/reset 复位指令")

    def on_push(self) -> None:
        if self.push_active:
            return
        fx = self.var_fx.get()
        self.push_active = True
        self.var_status.set(f"正在施加外部推力 Fx = {fx:.1f} N (持续 2.0 s)...")

        def _worker():
            t0 = time.monotonic()
            while (time.monotonic() - t0) <= 2.0 and rclpy.ok():
                self.node.publish_wrench(fx, 0.0, 0.0)
                time.sleep(0.02)
            for _ in range(5):
                self.node.publish_wrench(0.0, 0.0, 0.0)
                time.sleep(0.02)
            self.push_active = False
            self.root.after(0, lambda: self.var_status.set("推力已撤销，观察末端柔顺回弹"))

        threading.Thread(target=_worker, daemon=True).start()

    def _tick(self) -> None:
        if self.circle_active:
            t = time.monotonic() - self.circle_t0
            self.var_x.set(HOME_POS[0] + 0.08 * math.cos(0.8 * t))
            self.var_y.set(HOME_POS[1] + 0.08 * math.sin(0.8 * t))
            self.var_z.set(HOME_POS[2])

        self.node.publish_target(self.var_x.get(), self.var_y.get(), self.var_z.get())
        rclpy.spin_once(self.node, timeout_sec=0.0)
        self.root.after(40, self._tick)  # 25 Hz


def main() -> None:
    rclpy.init()
    node = SliderTargetNode()
    root = tk.Tk()
    TargetSliderApp(root, node)
    try:
        root.mainloop()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
