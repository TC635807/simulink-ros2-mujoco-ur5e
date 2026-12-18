#!/usr/bin/env python3
"""
ROS 2 <-> MuJoCo UR5e 纯力矩仿真桥接节点
=========================================
功能：
  1. 加载复用自 vlm_admittance 的纯力矩版 UR5e 模型 (scene_ur5e_torque.xml)
  2. 发布标准 ROS 2 状态话题（无需编译自定义 msg，MATLAB ROS Toolbox 开箱即用）：
       - /ur5e/joint_states   (sensor_msgs/JointState)
       - /ur5e/ee_pose        (geometry_msgs/PoseStamped)
       - /ur5e/ee_wrench      (geometry_msgs/WrenchStamped)
  3. 订阅 MATLAB 控制与外力扰动话题：
       - /ur5e/torque_cmd         (std_msgs/Float64MultiArray, 6 维关节力矩 N·m)
       - /ur5e/target_pose        (geometry_msgs/PoseStamped, 更新 3D 绿色目标球)
       - /ur5e/disturbance_wrench (geometry_msgs/WrenchStamped, 可重复的外部推力)
  4. 提供服务：
       - /sim/reset (std_srvs/Trigger) 一键复位机械臂
  5. 安全待机看门狗：在 MATLAB 尚未启动或停止发送力矩时，自动启用重力补偿+阻尼保持，
     防止机械臂在自由落体下砸向地面。
"""
from __future__ import annotations

import argparse
import os
import threading
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped, WrenchStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger


JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

TORQUE_LIMITS = np.array([150.0, 150.0, 150.0, 28.0, 28.0, 28.0], dtype=float)
STANDBY_KD = np.array([30.0, 30.0, 25.0, 8.0, 8.0, 4.0], dtype=float)
STANDBY_KP = np.array([120.0, 120.0, 100.0, 30.0, 30.0, 15.0], dtype=float)


def mat_to_quat_xyzw(mat9: np.ndarray) -> np.ndarray:
    """将 MuJoCo 3x3 旋转矩阵 (9元素) 转为 ROS 2 四元数 [x, y, z, w]。"""
    quat_wxyz = np.zeros(4, dtype=float)
    mujoco.mju_mat2Quat(quat_wxyz, mat9)
    return np.array([quat_wxyz[1], quat_wxyz[2], quat_wxyz[3], quat_wxyz[0]], dtype=float)


class MujocoUR5eBridge(Node):
    def __init__(self, model_path: str, mode: str = "realtime", ctrl_hz: float = 100.0, headless: bool = False):
        super().__init__("mujoco_ur5e_bridge")

        self.mode = mode
        self.ctrl_hz = float(ctrl_hz)
        self.headless = headless

        # 加载 MuJoCo 模型
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)
        self.dt_sim = float(self.model.opt.timestep)
        self.substeps = max(1, int(round((1.0 / self.ctrl_hz) / self.dt_sim)))

        # 关键 ID 查找
        self.ee_site_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "attachment_site")
        self.ee_body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "wrist_3_link")
        self.target_body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "target_marker")
        self.target_mocap_id = (
            int(self.model.body_mocapid[self.target_body_id]) if self.target_body_id >= 0 else -1
        )
        self.home_key_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_KEY, "home")

        # 状态与锁
        self.lock = threading.Lock()
        self.torque_cmd = np.zeros(6, dtype=float)
        self.last_cmd_time = 0.0
        self.cmd_received_event = threading.Event()
        self.scripted_wrench = np.zeros(6, dtype=float)  # [fx, fy, fz, tx, ty, tz] 世界系
        self.last_wrench_time = 0.0
        self.target_pos = np.array([0.45, 0.15, 0.45], dtype=float)
        self.hold_qpos = np.array([-1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0.0], dtype=float)

        self._reset_sim_unlocked()

        # QoS（Best-Effort 适合高频实时流，Reliable 适合同步模式）
        qos_ctrl = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        # 发布者
        self.pub_joint = self.create_publisher(JointState, "/ur5e/joint_states", qos_ctrl)
        self.pub_ee_pose = self.create_publisher(PoseStamped, "/ur5e/ee_pose", qos_ctrl)
        self.pub_ee_wrench = self.create_publisher(WrenchStamped, "/ur5e/ee_wrench", qos_ctrl)

        # 订阅者
        self.sub_torque = self.create_subscription(
            Float64MultiArray, "/ur5e/torque_cmd", self._cb_torque, qos_ctrl
        )
        self.sub_target = self.create_subscription(
            PoseStamped, "/ur5e/target_pose", self._cb_target_pose, qos_ctrl
        )
        self.sub_disturb = self.create_subscription(
            WrenchStamped, "/ur5e/disturbance_wrench", self._cb_disturbance, qos_ctrl
        )

        # 复位服务
        self.srv_reset = self.create_service(Trigger, "/sim/reset", self._cb_reset)

        self.get_logger().info(
            f"MuJoCo UR5e 桥接节点启动完成 | mode={self.mode} | dt_sim={self.dt_sim}s | "
            f"ctrl_hz={self.ctrl_hz}Hz (substeps={self.substeps}) | headless={self.headless}"
        )

    def _reset_sim_unlocked(self) -> None:
        mujoco.mj_resetData(self.model, self.data)
        if self.home_key_id >= 0:
            mujoco.mj_resetDataKeyframe(self.model, self.data, self.home_key_id)
        self.data.ctrl[:6] = 0.0
        self.data.xfrc_applied[:] = 0.0
        self.torque_cmd[:] = 0.0
        self.scripted_wrench[:] = 0.0
        self.last_cmd_time = 0.0
        self.hold_qpos = self.data.qpos[:6].copy()
        mujoco.mj_forward(self.model, self.data)
        # 将绿色目标球初始化到当前末端位置
        self.target_pos = self.data.site_xpos[self.ee_site_id].copy()
        if self.target_mocap_id >= 0:
            self.data.mocap_pos[self.target_mocap_id] = self.target_pos

    def _cb_torque(self, msg: Float64MultiArray) -> None:
        if len(msg.data) < 6:
            return
        with self.lock:
            self.torque_cmd = np.clip(np.array(msg.data[:6], dtype=float), -TORQUE_LIMITS, TORQUE_LIMITS)
            self.last_cmd_time = time.monotonic()
        self.cmd_received_event.set()

    def _cb_target_pose(self, msg: PoseStamped) -> None:
        with self.lock:
            self.target_pos = np.array(
                [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z], dtype=float
            )
            if self.target_mocap_id >= 0:
                self.data.mocap_pos[self.target_mocap_id] = self.target_pos

    def _cb_disturbance(self, msg: WrenchStamped) -> None:
        with self.lock:
            self.scripted_wrench = np.array(
                [
                    msg.wrench.force.x,
                    msg.wrench.force.y,
                    msg.wrench.force.z,
                    msg.wrench.torque.x,
                    msg.wrench.torque.y,
                    msg.wrench.torque.z,
                ],
                dtype=float,
            )
            self.last_wrench_time = time.monotonic()

    def _cb_reset(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        with self.lock:
            self._reset_sim_unlocked()
        response.success = True
        response.message = "UR5e simulation reset to home keyframe."
        self.get_logger().info("收到 /sim/reset，机械臂已复位至 home 位姿。")
        return response

    def publish_state(self) -> None:
        """发布关节状态、末端位姿与末端外力。"""
        now = self.get_clock().now().to_msg()
        with self.lock:
            qpos = self.data.qpos[:6].copy()
            qvel = self.data.qvel[:6].copy()
            effort = self.data.actuator_force[:6].copy()
            ee_pos = self.data.site_xpos[self.ee_site_id].copy()
            ee_quat = mat_to_quat_xyzw(self.data.site_xmat[self.ee_site_id])
            # 读取末端连杆实际受到的外部广义力（涵盖脚本注入推力 + MuJoCo 鼠标拖拽）
            total_wrench = self.data.xfrc_applied[self.ee_body_id, :].copy()

        # 1. /ur5e/joint_states
        js = JointState()
        js.header.stamp = now
        js.name = JOINT_NAMES
        js.position = qpos.tolist()
        js.velocity = qvel.tolist()
        js.effort = effort.tolist()
        self.pub_joint.publish(js)

        # 2. /ur5e/ee_pose
        ps = PoseStamped()
        ps.header.stamp = now
        ps.header.frame_id = "world"
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = ee_pos.tolist()
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = (
            ee_quat.tolist()
        )
        self.pub_ee_pose.publish(ps)

        # 3. /ur5e/ee_wrench
        ws = WrenchStamped()
        ws.header.stamp = now
        ws.header.frame_id = "world"
        ws.wrench.force.x, ws.wrench.force.y, ws.wrench.force.z = total_wrench[:3].tolist()
        ws.wrench.torque.x, ws.wrench.torque.y, ws.wrench.torque.z = total_wrench[3:].tolist()
        self.pub_ee_wrench.publish(ws)

    def step_physics(self, timeout_watchdog: float = 0.5) -> None:
        """推进一个控制周期（substeps 步 MuJoCo 物理仿真）。"""
        now_mono = time.monotonic()
        with self.lock:
            # 判断 MATLAB 是否在线
            matlab_alive = (self.last_cmd_time > 0.0) and ((now_mono - self.last_cmd_time) < timeout_watchdog)
            if not matlab_alive:
                # 安全待机：重力补偿 + 柔和 PD 保持当前位置，避免未连接 MATLAB 时自由坠落
                tau = (
                    self.data.qfrc_bias[:6]
                    + STANDBY_KP * (self.hold_qpos - self.data.qpos[:6])
                    - STANDBY_KD * self.data.qvel[:6]
                )
                self.data.ctrl[:6] = np.clip(tau, -TORQUE_LIMITS, TORQUE_LIMITS)
            else:
                self.hold_qpos = self.data.qpos[:6].copy()
                self.data.ctrl[:6] = self.torque_cmd

            # 若超过 0.5s 没有新扰动话题更新，则脚本外力自动归零
            if self.last_wrench_time > 0.0 and (now_mono - self.last_wrench_time) > 0.5:
                self.scripted_wrench[:] = 0.0

            for _ in range(self.substeps):
                # 叠加脚本推力（若用户未用鼠标拖拽，则直接施加脚本外力）
                if np.any(self.scripted_wrench != 0.0):
                    self.data.xfrc_applied[self.ee_body_id, :] = self.scripted_wrench
                mujoco.mj_step(self.model, self.data)


def main() -> None:
    default_model = str(
        Path(__file__).resolve().parent.parent / "assets" / "ur5e" / "scene_ur5e_torque.xml"
    )
    parser = argparse.ArgumentParser(description="ROS 2 <-> MuJoCo UR5e Torque Bridge")
    parser.add_argument("--model", type=str, default=default_model, help="MuJoCo scene XML 路径")
    parser.add_argument("--mode", choices=["realtime", "sync"], default="realtime", help="运行模式")
    parser.add_argument("--hz", type=float, default=100.0, help="控制/话题发布频率 (Hz)")
    parser.add_argument("--headless", action="store_true", help="无界面模式")
    args = parser.parse_args()

    rclpy.init()
    node = MujocoUR5eBridge(args.model, mode=args.mode, ctrl_hz=args.hz, headless=args.headless)

    # ROS 2 回调在后台线程运行，主线程留给 MuJoCo Viewer
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    viewer = None
    if not args.headless:
        viewer = mujoco.viewer.launch_passive(node.model, node.data)
        viewer.cam.azimuth = 135.0
        viewer.cam.elevation = -22.0
        viewer.cam.distance = 1.6
        viewer.cam.lookat[:] = [0.25, 0.0, 0.45]

    ctrl_dt = 1.0 / args.hz
    try:
        while rclpy.ok():
            if viewer is not None and not viewer.is_running():
                break

            t0 = time.monotonic()
            node.publish_state()

            if args.mode == "sync":
                # 同步步进模式：等待 MATLAB 返回该帧力矩指令（超时 0.1s 自动维持待机防卡死）
                node.cmd_received_event.wait(timeout=0.1)
                node.cmd_received_event.clear()
                node.step_physics(timeout_watchdog=1.0)
            else:
                node.step_physics(timeout_watchdog=0.5)

            if viewer is not None:
                with node.lock:
                    viewer.sync()

            if args.mode == "realtime":
                elapsed = time.monotonic() - t0
                if elapsed < ctrl_dt:
                    time.sleep(ctrl_dt - elapsed)
    except KeyboardInterrupt:
        pass
    finally:
        if viewer is not None:
            viewer.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
