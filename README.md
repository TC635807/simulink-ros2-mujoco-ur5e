# UR5e 机械臂末端导纳与力矩控制系统（MATLAB + ROS 2 + MuJoCo）

《控制系统仿真与计算机辅助设计》课程大作业工程仓库。

## 一、系统架构

* **控制与辨识核心**：MATLAB / Simulink（ROS Toolbox + System Identification Toolbox）
  * **外环**：笛卡尔空间导纳控制 $M_d(\ddot{x}_c-\ddot{x}_{\text{ref}}) + D_d(\dot{x}_c-\dot{x}_{\text{ref}}) + K_d(x_c-x_{\text{ref}}) = f_{\text{ext}}$
  * **中层**：阻尼最小二乘微分逆运动学（DLS IK + 零空间姿态保持）
  * **内环**：关节位置 → 关节力矩转换（基准 PID vs 改进重力补偿前馈 CTC + 变阻尼导纳）
* **通信桥梁**：ROS 2（全标准消息，免编译自定义 msg）
  * 反馈：`/ur5e/joint_states`、`/ur5e/ee_pose`、`/ur5e/ee_wrench`
  * 指令：`/ur5e/torque_cmd`、`/ur5e/target_pose`、`/ur5e/disturbance_wrench`
* **物理仿真环境**：MuJoCo（复用自 `vlm_admittance` 的纯 UR5e 模型，改装为纯力矩驱动 `<motor>`）

## 二、目录结构

```text
ROS2simulink/
├── assets/ur5e/                       # UR5e mesh 与纯力矩版场景 (ur5e_torque.xml, scene_ur5e_torque.xml)
├── ros2_mujoco_bridge/                # ROS 2 <-> MuJoCo 桥接节点与推力注入工具
│   ├── mujoco_ur5e_node.py            # 主仿真节点（支持 realtime/sync 模式与安全看门狗）
│   ├── disturbance_injector.py        # 可重复外部推力脉冲注入工具
│   └── run_sim.sh                     # 一键启动脚本
├── matlab_control/
│   ├── 01_sysid/                      # 实验建模：ROS 2 数据采集 (collect_id_data_ros2.m) + 系统辨识 (run_sysid.m)
│   ├── 02_kinematics_dynamics/        # 精确匹配 ur5e_torque.xml 的 FK / 雅可比 / 重力补偿 (ur5e_fk_jac_grav.m)
│   ├── 03_controllers/                # 统一参数配置 (init_params.m)
│   ├── 04_simulink/                   # Simulink 框图：离线预测 (ur5e_admittance_offline_mil.slx) + ROS2联仿 (ur5e_admittance_ros2_hil.slx)
│   └── 05_eval_plots/                 # 自动生成报告对比图 (plot_comparison.m)
├── data/                              # 采集的实验数据与辨识模型 (.mat)
└── report/                            # 导出的高清对比图与报告素材
```

## 三、快速运行流程

### 1. 启动 MuJoCo + ROS 2 仿真环境（Ubuntu / WSL2 终端）
```bash
cd ros2_mujoco_bridge
chmod +x run_sim.sh
./run_sim.sh realtime 100
```
* **交互测试柔顺退让**：在弹出的 MuJoCo 3D 窗口中按住 **`Ctrl + 鼠标右键`** 拖拽红色末端球，即可实时施加外力观察退让与回弹。
* **定量重复推力测试**：另开一个终端运行：
  ```bash
  python3 disturbance_injector.py --fx 15 --duration 2.0
  ```

### 2. 第 2 章：实验建模与系统辨识（MATLAB）
1. 保持 MuJoCo 桥接节点运行，在 MATLAB 中执行 `matlab_control/01_sysid/collect_id_data_ros2.m` 采集激励数据至 `data/sysid_raw.mat`；
2. 执行 `matlab_control/01_sysid/run_sysid.m` 完成 `tfest` / `n4sid` 系统辨识与交叉验证，自动输出 `report/fig_sysid_validation.png`。

### 3. 第 3 章：Simulink 仿真与性能改进（MATLAB）
1. **离线性能预测（无需开 MuJoCo）**：打开 `matlab_control/04_simulink/ur5e_admittance_offline_mil.slx` 运行，或直接运行 `matlab_control/05_eval_plots/plot_comparison.m` 一键导出基准 vs 改进对比图。
2. **ROS 2 + MuJoCo 联仿**：打开 `matlab_control/04_simulink/ur5e_admittance_ros2_hil.slx`，在 `Target_Trajectory` 中切换 `traj_mode`（`1=定点`, `2=画圆`），在 `Admittance_Outer_Loop` 与 `DLS_IK_and_Torque_Inner_Loop` 中切换 `ctrl_mode`（`1=基准`, `2=改进`），点击 **Run** 即可实时控制 MuJoCo 机械臂。
