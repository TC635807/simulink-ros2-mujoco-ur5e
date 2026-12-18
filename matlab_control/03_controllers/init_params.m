%% UR5e 导纳与力矩控制统一参数配置脚本
% 在运行 Simulink 模型或 MATLAB 脚本前先执行本脚本

% 添加本工程 MATLAB 路径
proj_root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(proj_root));

%% 1. 仿真与控制周期
cfg.dt       = 0.01;          % 控制周期 10 ms (100 Hz)
cfg.T_sim    = 12.0;          % 单次仿真时长 (s)
cfg.q_home   = [-pi/2; -pi/2; pi/2; -pi/2; -pi/2; 0];
[p_home, R_home, ~, ~] = ur5e_fk_jac_grav(cfg.q_home);
cfg.p_home   = p_home;
cfg.R_home   = R_home;

%% 2. 任务模式选择
% traj_mode: 1 = 自由空间定点保持/阶跃目标；2 = 自由空间水平画圆轨迹
cfg.traj_mode    = 2;
cfg.circle_center = p_home + [0.05; 0.00; -0.05];
cfg.circle_radius = 0.08;     % 圆半径 8 cm
cfg.circle_omega  = 0.8;      % 角速度 (rad/s)
cfg.setpoint_pos  = p_home + [0.08; 0.05; -0.04];

%% 3. 控制器模式选择（用于第 3 章基准 vs 改进对比）
% ctrl_mode:
%   1 = 基准方案：固定导纳参数 + 关节 PID 力矩内环（无重力补偿）
%   2 = 改进方案：变阻尼自适应导纳 + 重力前馈补偿 (CTC) 力矩内环
cfg.ctrl_mode = 2;

%% 4. 外环 6 维导纳控制参数: M_d * x_dd + D_d * x_d + K_d * (x - x_ref) = f_ext
cfg.M_pos = [3.0; 3.0; 3.0];          % 平动虚拟质量 (kg)
cfg.K_pos = [180.0; 180.0; 180.0];    % 平动虚拟刚度 (N/m) -> 15N 推力下稳态退让约 8.3 cm
cfg.D_pos = [38.0; 38.0; 38.0];       % 基准阻尼 (N·s/m), 阻尼比 zeta ≈ 0.82
cfg.D_pos_adapt_gain = 1.2;           % 改进方案：基于速度/外力变化率的自适应阻尼增益
cfg.admit_pos_limit  = 0.15;          % 末端最大允许柔顺偏移 (m)

%% 5. 中层 DLS 逆运动学参数
cfg.ik_lambda = 0.03;                 % 阻尼最小二乘阻尼系数
cfg.ik_kp_pos = 12.0;                 % 任务空间位置闭环增益
cfg.ik_kp_rot = 6.0;                  % 任务空间姿态闭环增益
cfg.ik_null_k = 1.5;                  % 零空间回 home 增益

%% 6. 内环关节力矩控制参数 (6 关节，匹配 100 Hz 闭环相位裕度，实测 0.8 mm 稳态精度)
cfg.kp_joint  = [60; 60; 45; 18; 12; 6];
cfg.kd_joint  = [12; 12; 8;  2.5; 1.8; 0.8];
cfg.ki_joint  = [15; 15; 12; 4;  3;  1.5];
cfg.tau_limit = [150; 150; 150; 28; 28; 28];

%% 7. 离线 MIL 仿真用的外部推力脉冲（用于无 MuJoCo 时复现对比曲线）
cfg.disturb_t_start = 4.0;            % 施加推力起始时刻 (s)
cfg.disturb_t_end   = 6.5;            % 撤销推力时刻 (s)
cfg.disturb_force   = [15.0; 0.0; 0.0]; % 世界系 +X 方向 15 N 推力

%% 8. 打包成向量供 Simulink MATLAB Function 读取
% 参数向量打包（方便 Simulink 端口传递）
cfg_vec = [ ...
    cfg.dt;
    cfg.traj_mode;
    cfg.ctrl_mode;
    cfg.circle_center;
    cfg.circle_radius;
    cfg.circle_omega;
    cfg.setpoint_pos;
    cfg.M_pos;
    cfg.K_pos;
    cfg.D_pos;
    cfg.D_pos_adapt_gain;
    cfg.admit_pos_limit;
    cfg.ik_lambda;
    cfg.ik_kp_pos;
    cfg.ik_kp_rot;
    cfg.ik_null_k;
    cfg.kp_joint;
    cfg.kd_joint;
    cfg.ki_joint;
    cfg.tau_limit;
    cfg.q_home];

fprintf('[init_params] 参数加载完成 | traj_mode=%d | ctrl_mode=%d | Home EE=[%.3f, %.3f, %.3f] m\n', ...
    cfg.traj_mode, cfg.ctrl_mode, cfg.p_home(1), cfg.p_home(2), cfg.p_home(3));
