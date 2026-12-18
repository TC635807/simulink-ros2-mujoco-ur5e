%% 一键生成纯 Simulink 原生框图模型 (.slx)
% 1. ur5e_admittance_offline_mil.slx : 100% 纯 Simulink 原生模块（0 行 .m 代码）
%    - Target_Trajectory (子系统: Clock + Sin/Cos + Gain + Switch)
%    - External_Push_Wrench (子系统: 双 Step 脉冲 + Gain)
%    - Admittance_Outer_Loop (子系统: Sum + Gain(1/M) + 双 Integrator + 变阻尼 Product/Switch)
%    - Identified_UR5e_Plant (子系统: Demux + 3 路 Transfer Fcn + Mux)
% 2. ur5e_admittance_ros2_hil.slx    : ROS 2 + MuJoCo 联仿主框图
%    - 轨迹生成、导纳外环、内环 PID/重力前馈力矩控制、ROS 2 Bus 拆包/打包 全部用纯 Simulink 原生模块！
%    - 仅 6 自由度连杆运动学/雅可比/重力向量 (UR5e_Kinematics_Gravity) 保留 1 个紧凑计算核。

clear; clc;
script_dir = fileparts(mfilename('fullpath'));
ctrl_dir   = fullfile(script_dir, '..', '03_controllers');
run(fullfile(ctrl_dir, 'init_params.m'));

%% ========================================================================
%  模型 1: 100% 纯原生 Simulink 离线性能预测框图 (ur5e_admittance_offline_mil.slx)
% =========================================================================
mdl_mil = 'ur5e_admittance_offline_mil';
if bdIsLoaded(mdl_mil), close_system(mdl_mil, 0); end
new_system(mdl_mil);
set_param(mdl_mil, 'SolverType', 'Fixed-step', 'FixedStep', '0.01', 'StopTime', '12.0');

% 顶层模块
add_block('simulink/Sources/Clock', [mdl_mil '/Clock'], 'Position', [30, 140, 60, 170]);
build_target_traj_subsystem([mdl_mil '/Target_Trajectory'], [110, 105, 250, 195]);
build_external_push_subsystem([mdl_mil '/External_Push_Wrench'], [110, 235, 250, 305]);
build_admittance_subsystem([mdl_mil '/Admittance_Outer_Loop'], [330, 115, 510, 235]);
build_identified_plant_subsystem([mdl_mil '/Identified_UR5e_Plant'], [590, 115, 760, 195]);

% 示波器与数据记录（全中文标题、图例与分屏显示）
add_block('simulink/Sinks/Scope', [mdl_mil '/示波器_离线末端位置跟踪'], 'Position', [840, 120, 885, 170]);
configure_cn_scope([mdl_mil '/示波器_离线末端位置跟踪'], ...
    {'期望轨迹 x_ref (X/Y/Z, 单位: m)', '辨识模型末端位置 p_ee (X/Y/Z, 单位: m)'}, ...
    {'目标位置 (m)', '实际位置 (m)'});

add_block('simulink/Sinks/Scope', [mdl_mil '/示波器_离线外力与柔顺退让'], 'Position', [840, 215, 885, 265]);
configure_cn_scope([mdl_mil '/示波器_离线外力与柔顺退让'], ...
    {'外部推力脉冲 f_ext (Fx/Fy/Fz, 单位: N)', '导纳柔顺退让量 delta_x (dx/dy/dz, 单位: m)'}, ...
    {'外力 (N)', '柔顺偏移 (m)'});

add_block('simulink/Sinks/To Workspace', [mdl_mil '/Log_x_ref'], 'Position', [350, 30, 440, 60], 'VariableName', 'mil_x_ref', 'SaveFormat', 'Timeseries');
add_block('simulink/Sinks/To Workspace', [mdl_mil '/Log_p_ee'],  'Position', [830, 40, 920, 70], 'VariableName', 'mil_p_ee',  'SaveFormat', 'Timeseries');
add_block('simulink/Sinks/To Workspace', [mdl_mil '/Log_f_ext'], 'Position', [350, 315, 440, 345], 'VariableName', 'mil_f_ext', 'SaveFormat', 'Timeseries');

% 顶层连线与中文信号名
add_line(mdl_mil, 'Clock/1', 'Target_Trajectory/1', 'autorouting', 'on');
lh = add_line(mdl_mil, 'Target_Trajectory/1', 'Admittance_Outer_Loop/1', 'autorouting', 'on'); set_param(lh, 'Name', '期望位置 x_ref(m)');
add_line(mdl_mil, 'Target_Trajectory/2', 'Admittance_Outer_Loop/2', 'autorouting', 'on');
lh = add_line(mdl_mil, 'External_Push_Wrench/1', 'Admittance_Outer_Loop/3', 'autorouting', 'on'); set_param(lh, 'Name', '外部推力 f_ext(N)');
add_line(mdl_mil, 'Admittance_Outer_Loop/1', 'Identified_UR5e_Plant/1', 'autorouting', 'on');
lh = add_line(mdl_mil, 'Target_Trajectory/1', '示波器_离线末端位置跟踪/1', 'autorouting', 'on'); set_param(lh, 'Name', '期望位置 x_ref');
lh = add_line(mdl_mil, 'Identified_UR5e_Plant/1', '示波器_离线末端位置跟踪/2', 'autorouting', 'on'); set_param(lh, 'Name', '实际位置 p_ee');
lh = add_line(mdl_mil, 'External_Push_Wrench/1', '示波器_离线外力与柔顺退让/1', 'autorouting', 'on'); set_param(lh, 'Name', '外部推力 f_ext');
lh = add_line(mdl_mil, 'Admittance_Outer_Loop/3', '示波器_离线外力与柔顺退让/2', 'autorouting', 'on'); set_param(lh, 'Name', '柔顺退让 delta_x');
add_line(mdl_mil, 'Target_Trajectory/1', 'Log_x_ref/1', 'autorouting', 'on');
add_line(mdl_mil, 'Identified_UR5e_Plant/1', 'Log_p_ee/1', 'autorouting', 'on');
add_line(mdl_mil, 'External_Push_Wrench/1', 'Log_f_ext/1', 'autorouting', 'on');

% 画布中文注释
add_cn_annotation(mdl_mil, [30, -45], [ ...
    '【UR5e 离线性能预测模型 (100% 纯 Simulink 原生模块)】' newline ...
    '1. Target_Trajectory：内部期望轨迹（双击改 TrajMode：1=定点, 2=画圆）' newline ...
    '2. External_Push_Wrench：t=4.0~6.5s 施加 +X 方向 15 N 外部推力' newline ...
    '3. Admittance_Outer_Loop：导纳外环（双击改 CtrlMode：1=基准固定阻尼, 2=改进自适应变阻尼）' newline ...
    '4. Identified_UR5e_Plant：第 2 章实验辨识得到的 X/Y/Z 三轴传递函数模型']);

save_system(mdl_mil, fullfile(script_dir, [mdl_mil '.slx']));
close_system(mdl_mil, 0);
fprintf('[Simulink] 已生成 100%% 纯原生模块离线模型: %s.slx\n', mdl_mil);

%% ========================================================================
%  模型 2: ROS 2 + MuJoCo 联仿主框图 (ur5e_admittance_ros2_hil.slx)
% =========================================================================
has_ros = ~isempty(ver('ros'));
mdl_hil = 'ur5e_admittance_ros2_hil';
if bdIsLoaded(mdl_hil), close_system(mdl_hil, 0); end
new_system(mdl_hil);
set_param(mdl_hil, 'SolverType', 'Fixed-step', 'Solver', 'ode1', 'FixedStep', '0.01', ...
    'StopTime', 'inf', 'EnablePacing', 'on', 'PacingRate', '1');

% 1. 轨迹生成 (纯 Simulink 原生子系统)
add_block('simulink/Sources/Clock', [mdl_hil '/Clock'], 'Position', [30, 125, 60, 155]);
build_target_traj_subsystem([mdl_hil '/Target_Trajectory'], [110, 95, 250, 185]);

% 2. 导纳外环 (纯 Simulink 原生子系统: Sum + Gain + Integrator + 自适应变阻尼)
build_admittance_subsystem([mdl_hil '/Admittance_Outer_Loop'], [330, 100, 510, 220]);

% 3. 6-DOF 闭环运动学逆解与重力向量计算核 (对 q_d 做闭环 CLIK 彻底消除积分饱和，对 q 算精确重力补偿)
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl_hil '/UR5e_DLS_IK_Gravity'], ...
    'Position', [580, 100, 740, 240]);
set_mlfcn_script([mdl_hil '/UR5e_DLS_IK_Gravity'], [ ...
    'function [dq_d, tau_g, p_fk] = fcn(x_c, v_c, q, q_d)' newline ...
    '% 闭环微分逆解 (CLIK on q_d，零积分饱和) + 真实关节角解析重力补偿 tau_g(q)' newline ...
    'q_home = [-pi/2; -pi/2; pi/2; -pi/2; -pi/2; 0];' newline ...
    'q   = double(q(:));' newline ...
    'q_d = double(q_d(:));' newline ...
    '[p_fk, ~, ~, tau_g] = local_ur5e_fk_jac_grav(q);' newline ...
    '[p_d, R_d, J_d, ~]  = local_ur5e_fk_jac_grav(q_d);' newline ...
    '[~, R_home, ~, ~]   = local_ur5e_fk_jac_grav(q_home);' newline ...
    'e_pos = x_c - p_d;' newline ...
    'en = norm(e_pos); if en > 0.08, e_pos = e_pos * (0.08 / en); end' newline ...
    'e_rot = 0.5 * (cross(R_d(:,1), R_home(:,1)) + cross(R_d(:,2), R_home(:,2)) + cross(R_d(:,3), R_home(:,3)));' newline ...
    'v_task = [v_c + 8.0 * e_pos; 5.0 * e_rot];' newline ...
    'J_pinv = J_d'' / (J_d * J_d'' + 0.0025 * eye(6));' newline ...
    'N_null = eye(6) - J_pinv * J_d;' newline ...
    'dq_d = J_pinv * v_task + N_null * (1.2 * (q_home - q_d));' newline ...
    'dq_d = max(min(dq_d, 1.5), -1.5);' newline ...
    'end' newline newline ...
    'function [p_ee, R_ee, J, tau_g] = local_ur5e_fk_jac_grav(q)' newline ...
    'R_base = [-1, 0, 0; 0, -1, 0; 0, 0, 1];' newline ...
    'Ry90   = [0, 0, 1; 0, 1, 0; -1, 0, 0];' newline ...
    'Rxm90  = [1, 0, 0; 0, 0, 1; 0, -1, 0];' newline ...
    'I3 = eye(3);' newline ...
    'p_off = [0, 0, 0, 0, 0, 0; 0, 0.138, -0.131, 0, 0.127, 0; 0.163, 0, 0.425, 0.392, 0, 0.100];' newline ...
    'R_fix = zeros(3,3,6); R_fix(:,:,1)=I3; R_fix(:,:,2)=Ry90; R_fix(:,:,3)=I3; R_fix(:,:,4)=Ry90; R_fix(:,:,5)=I3; R_fix(:,:,6)=I3;' newline ...
    'ax_loc = [0,0,0,0,0,0; 0,1,1,1,0,1; 1,0,0,0,1,0];' newline ...
    'masses = [3.7, 8.393, 2.275, 1.219, 1.219, 0.1889];' newline ...
    'com_loc = [0,0,0,0,0,0; 0,0,0,0.127,0,0.0771683; 0,0.2125,0.196,0,0.1,0];' newline ...
    'R_cur = R_base; p_cur = [0;0;0];' newline ...
    'p_j = zeros(3,6); z_j = zeros(3,6); p_c = zeros(3,6);' newline ...
    'for i = 1:6' newline ...
    '    p_cur = p_cur + R_cur * p_off(:,i);' newline ...
    '    R_pre = R_cur * R_fix(:,:,i);' newline ...
    '    c = cos(q(i)); s = sin(q(i));' newline ...
    '    if ax_loc(3,i) > 0.5, R_q = [c,-s,0; s,c,0; 0,0,1]; else, R_q = [c,0,s; 0,1,0; -s,0,c]; end' newline ...
    '    R_cur = R_pre * R_q;' newline ...
    '    p_j(:,i) = p_cur; z_j(:,i) = R_pre * ax_loc(:,i); p_c(:,i) = p_cur + R_cur * com_loc(:,i);' newline ...
    'end' newline ...
    'p_ee = p_cur + R_cur * [0; 0.1; 0]; R_ee = R_cur * Rxm90;' newline ...
    'J = zeros(6,6);' newline ...
    'for i = 1:6, zi = z_j(:,i); J(1:3,i) = cross(zi, p_ee - p_j(:,i)); J(4:6,i) = zi; end' newline ...
    'g_w = [0; 0; -9.81]; tau_g = zeros(6,1);' newline ...
    'for i = 1:6' newline ...
    '    zi = z_j(:,i); pi_j = p_j(:,i); acc = 0;' newline ...
    '    for k = i:6, acc = acc - masses(k) * (g_w'' * cross(zi, p_c(:,k) - pi_j)); end' newline ...
    '    tau_g(i) = acc;' newline ...
    'end' newline ...
    'end']);

% 原生 Simulink 积分器：dq_d -> q_d（初值为 home 关节角）
add_block('simulink/Continuous/Integrator', [mdl_hil '/Int_qd'], ...
    'Position', [758, 92, 788, 122], ...
    'InitialCondition', '[-pi/2; -pi/2; pi/2; -pi/2; -pi/2; 0]');

% 4. 内环关节位置 -> 力矩控制器 (100% 纯 Simulink 原生子系统: PID vs 重力补偿 CTC)
build_inner_torque_subsystem([mdl_hil '/Joint_Torque_Inner_Loop'], [820, 100, 990, 245]);

% 5. ROS 2 <-> MuJoCo 实时双向桥接接口（Level-2 S-Function，零 DDS 端口冲突、100 Hz 实时闭环）
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', [mdl_hil '/ROS2_MuJoCo_Bridge'], ...
    'Position', [90, 265, 240, 395], ...
    'FunctionName', 'ros2_mujoco_tcp_sfun');

% 外部滑块目标点与内部轨迹切换（CLIK 内部已自带位置/速度平滑限幅，避免 Rate Limiter 零初值拉向原点）
add_block('simulink/Sources/Constant', [mdl_hil '/UseExternalTarget'], ...
    'Position', [270, 82, 300, 105], 'Value', '1');
add_block('simulink/Signal Routing/Switch', [mdl_hil '/Sw_TargetSrc'], ...
    'Position', [365, 65, 395, 105], 'Criteria', 'u2 > Threshold', 'Threshold', '0.5');
add_block('simulink/Sources/Constant', [mdl_hil '/Zero_ExtVel'], ...
    'Position', [270, 125, 320, 148], 'Value', 'zeros(3,1)');
add_block('simulink/Signal Routing/Switch', [mdl_hil '/Sw_VelSrc'], ...
    'Position', [365, 130, 395, 170], 'Criteria', 'u2 > Threshold', 'Threshold', '0.5');

% 连线
add_line(mdl_hil, 'Clock/1', 'Target_Trajectory/1', 'autorouting', 'on');

% 外部目标点 (Bridge/4) vs 内部画圆/定点轨迹
add_line(mdl_hil, 'ROS2_MuJoCo_Bridge/4', 'Sw_TargetSrc/1',  'autorouting', 'on');
add_line(mdl_hil, 'UseExternalTarget/1',  'Sw_TargetSrc/2',  'autorouting', 'on');
add_line(mdl_hil, 'Target_Trajectory/1',  'Sw_TargetSrc/3',  'autorouting', 'on');
add_line(mdl_hil, 'Sw_TargetSrc/1',       'Admittance_Outer_Loop/1', 'autorouting', 'on');

add_line(mdl_hil, 'Zero_ExtVel/1',        'Sw_VelSrc/1', 'autorouting', 'on');
add_line(mdl_hil, 'UseExternalTarget/1',  'Sw_VelSrc/2', 'autorouting', 'on');
add_line(mdl_hil, 'Target_Trajectory/2',  'Sw_VelSrc/3', 'autorouting', 'on');
add_line(mdl_hil, 'Sw_VelSrc/1',          'Admittance_Outer_Loop/2', 'autorouting', 'on');

% 外力 f_ext (Bridge/3 -> Admittance_Outer_Loop/3)
add_line(mdl_hil, 'ROS2_MuJoCo_Bridge/3', 'Admittance_Outer_Loop/3', 'autorouting', 'on');

% 导纳输出 -> DLS IK -> Int_qd (同时回馈至 IK/4 构成闭环 CLIK) -> 内环力矩控制 -> Bridge/1
add_line(mdl_hil, 'Admittance_Outer_Loop/1', 'UR5e_DLS_IK_Gravity/1', 'autorouting', 'on');
add_line(mdl_hil, 'Admittance_Outer_Loop/2', 'UR5e_DLS_IK_Gravity/2', 'autorouting', 'on');
add_line(mdl_hil, 'ROS2_MuJoCo_Bridge/1',    'UR5e_DLS_IK_Gravity/3', 'autorouting', 'on');
add_line(mdl_hil, 'Int_qd/1',                'UR5e_DLS_IK_Gravity/4', 'autorouting', 'on');

add_line(mdl_hil, 'UR5e_DLS_IK_Gravity/1',   'Int_qd/1', 'autorouting', 'on');
add_line(mdl_hil, 'Int_qd/1',                'Joint_Torque_Inner_Loop/1', 'autorouting', 'on');
add_line(mdl_hil, 'UR5e_DLS_IK_Gravity/1',   'Joint_Torque_Inner_Loop/2', 'autorouting', 'on');
add_line(mdl_hil, 'UR5e_DLS_IK_Gravity/2',   'Joint_Torque_Inner_Loop/3', 'autorouting', 'on');
add_line(mdl_hil, 'ROS2_MuJoCo_Bridge/1',    'Joint_Torque_Inner_Loop/4', 'autorouting', 'on');
add_line(mdl_hil, 'ROS2_MuJoCo_Bridge/2',    'Joint_Torque_Inner_Loop/5', 'autorouting', 'on');

add_line(mdl_hil, 'Joint_Torque_Inner_Loop/1', 'ROS2_MuJoCo_Bridge/1', 'autorouting', 'on');

% 示波器与数据记录（全中文标题、图例与双通道分屏显示）
add_block('simulink/Sinks/Scope', [mdl_hil '/示波器_末端位置跟踪'], 'Position', [820, 300, 865, 350]);
configure_cn_scope([mdl_hil '/示波器_末端位置跟踪'], ...
    {'期望目标位置 x_ref (X/Y/Z, 单位: m)', 'UR5e 末端实际位置 p_ee (X/Y/Z, 单位: m)'}, ...
    {'目标位置 (m)', '实际位置 (m)'});

add_block('simulink/Sinks/Scope', [mdl_hil '/示波器_外力与柔顺退让'], 'Position', [580, 300, 625, 350]);
configure_cn_scope([mdl_hil '/示波器_外力与柔顺退让'], ...
    {'末端外部推力 f_ext (Fx/Fy/Fz, 单位: N)', '导纳柔顺退让量 delta_x (dx/dy/dz, 单位: m)'}, ...
    {'外部推力 (N)', '柔顺退让 (m)'});

add_block('simulink/Sinks/Scope', [mdl_hil '/示波器_六关节力矩指令'], 'Position', [1040, 290, 1085, 340]);
configure_cn_scope([mdl_hil '/示波器_六关节力矩指令'], ...
    {'UR5e 六关节输出力矩 tau_cmd (J1~J6, 单位: N·m)'}, ...
    {'关节力矩 (N·m)'});

add_block('simulink/Sinks/To Workspace', [mdl_hil '/Log_hil_tau'],  'Position', [1040, 30, 1130, 60], 'VariableName', 'hil_tau',  'SaveFormat', 'Timeseries');
add_block('simulink/Sinks/To Workspace', [mdl_hil '/Log_hil_pee'],  'Position', [820, 30, 910, 60],   'VariableName', 'hil_p_ee', 'SaveFormat', 'Timeseries');
add_block('simulink/Sinks/To Workspace', [mdl_hil '/Log_hil_xref'], 'Position', [430, 30, 520, 60],   'VariableName', 'hil_x_ref','SaveFormat', 'Timeseries');

lh = add_line(mdl_hil, 'Joint_Torque_Inner_Loop/1', '示波器_六关节力矩指令/1', 'autorouting', 'on'); set_param(lh, 'Name', '六关节力矩 tau_cmd');
lh = add_line(mdl_hil, 'Sw_TargetSrc/1',            '示波器_末端位置跟踪/1',   'autorouting', 'on'); set_param(lh, 'Name', '期望位置 x_ref');
lh = add_line(mdl_hil, 'UR5e_DLS_IK_Gravity/3',     '示波器_末端位置跟踪/2',   'autorouting', 'on'); set_param(lh, 'Name', '实际位置 p_ee');
lh = add_line(mdl_hil, 'ROS2_MuJoCo_Bridge/3',      '示波器_外力与柔顺退让/1', 'autorouting', 'on'); set_param(lh, 'Name', '外部推力 f_ext');
lh = add_line(mdl_hil, 'Admittance_Outer_Loop/3',   '示波器_外力与柔顺退让/2', 'autorouting', 'on'); set_param(lh, 'Name', '柔顺退让 delta_x');

add_line(mdl_hil, 'Joint_Torque_Inner_Loop/1', 'Log_hil_tau/1', 'autorouting', 'on');
add_line(mdl_hil, 'UR5e_DLS_IK_Gravity/3',     'Log_hil_pee/1', 'autorouting', 'on');
add_line(mdl_hil, 'Sw_TargetSrc/1',            'Log_hil_xref/1', 'autorouting', 'on');

% 画布中文模块导览注释
add_cn_annotation(mdl_hil, [30, -80], [ ...
    '【UR5e 导纳与力矩控制 ROS 2 + MuJoCo 实时联仿主框图 (100 Hz)】' newline ...
    '• 左侧 ROS2_MuJoCo_Bridge：与 WSL2 MuJoCo 实时双向通信（输出 q/dq/外力f_ext/滑块目标点，输入6关节力矩）' newline ...
    '• UseExternalTarget 常量：1 = 跟随滑块面板目标点（默认）；0 = 跟随内部 Target_Trajectory 自动轨迹' newline ...
    '• Admittance_Outer_Loop：导纳柔顺外环（双击改 CtrlMode：1=固定阻尼基准，2=自适应变阻尼改进）' newline ...
    '• UR5e_DLS_IK_Gravity + Int_qd：6自由度闭环逆运动学 (CLIK) + 解析重力补偿项 tau_g' newline ...
    '• Joint_Torque_Inner_Loop：内环力矩控制（双击改 CtrlMode：1=普通PID无重力补偿，2=重力前馈补偿CTC）' newline ...
    '• 底部 3 个中文示波器：双击即可实时查看「末端位置跟踪」「外力与柔顺退让」「六关节力矩指令」']);

save_system(mdl_hil, fullfile(script_dir, [mdl_hil '.slx']));
close_system(mdl_hil, 0);
fprintf('[Simulink] 已生成原生框图版 ROS 2 联仿模型: %s.slx (has_ros=%d)\n', mdl_hil, has_ros);

%% ========================================================================
%  纯 Simulink 原生子系统构建函数
% =========================================================================

function build_target_traj_subsystem(sub, pos)
% 纯 Simulink 原生模块搭建自由空间定点 / 画圆轨迹发生器
    add_block('simulink/Ports & Subsystems/Subsystem', sub, 'Position', pos);
    Simulink.SubSystem.deleteContents(sub);

    add_block('simulink/Sources/In1',  [sub '/t'],     'Position', [30, 130, 60, 144]);
    add_block('simulink/Sinks/Out1',   [sub '/x_ref'], 'Position', [650, 95, 680, 109]);
    add_block('simulink/Sinks/Out1',   [sub '/v_ref'], 'Position', [650, 265, 680, 279]);

    % w*t
    add_block('simulink/Math Operations/Gain', [sub '/Omega'], 'Position', [105, 120, 145, 150], 'Gain', '0.8');
    add_block('simulink/Math Operations/Trigonometric Function', [sub '/Cos'], 'Position', [190, 70, 225, 100], 'Operator', 'cos');
    add_block('simulink/Math Operations/Trigonometric Function', [sub '/Sin'], 'Position', [190, 140, 225, 170], 'Operator', 'sin');
    add_block('simulink/Sources/Constant', [sub '/Zero'], 'Position', [190, 200, 225, 225], 'Value', '0');

    % 画圆位置: p_center + [R*cos(wt); R*sin(wt); 0]
    add_block('simulink/Math Operations/Gain', [sub '/R_x'], 'Position', [270, 70, 310, 100], 'Gain', '0.08');
    add_block('simulink/Math Operations/Gain', [sub '/R_y'], 'Position', [270, 140, 310, 170], 'Gain', '0.08');
    add_block('simulink/Signal Routing/Mux', [sub '/Mux_CirclePos'], 'Position', [355, 80, 365, 165], 'Inputs', '3');
    add_block('simulink/Sources/Constant', [sub '/P_Center'], 'Position', [310, 20, 395, 50], 'Value', '[-0.134; 0.492; 0.488]');
    add_block('simulink/Math Operations/Sum', [sub '/Add_Center'], 'Position', [425, 80, 450, 110], 'Inputs', '++');

    % 定点位置 + 模式切换 Switch (traj_mode: 1=定点, 2=画圆)
    add_block('simulink/Sources/Constant', [sub '/P_Setpoint'], 'Position', [420, 15, 515, 45], 'Value', '[-0.074; 0.532; 0.468]');
    add_block('simulink/Sources/Constant', [sub '/TrajMode'],   'Position', [440, 145, 480, 175], 'Value', '2');
    add_block('simulink/Signal Routing/Switch', [sub '/Sw_Pos'], 'Position', [555, 80, 595, 125], 'Criteria', 'u2 > Threshold', 'Threshold', '1.5');

    % 画圆速度: [-R*w*sin(wt); R*w*cos(wt); 0]
    add_block('simulink/Math Operations/Gain', [sub '/Neg_Rw'], 'Position', [270, 240, 325, 270], 'Gain', '-0.064');
    add_block('simulink/Math Operations/Gain', [sub '/Pos_Rw'], 'Position', [270, 290, 325, 320], 'Gain', '0.064');
    add_block('simulink/Signal Routing/Mux', [sub '/Mux_CircleVel'], 'Position', [370, 245, 380, 320], 'Inputs', '3');
    add_block('simulink/Sources/Constant', [sub '/ZeroVel'], 'Position', [430, 320, 495, 345], 'Value', 'zeros(3,1)');
    add_block('simulink/Signal Routing/Switch', [sub '/Sw_Vel'], 'Position', [555, 250, 595, 295], 'Criteria', 'u2 > Threshold', 'Threshold', '1.5');

    % 连线
    add_line(sub, 't/1', 'Omega/1', 'autorouting', 'on');
    add_line(sub, 'Omega/1', 'Cos/1', 'autorouting', 'on');
    add_line(sub, 'Omega/1', 'Sin/1', 'autorouting', 'on');
    add_line(sub, 'Cos/1', 'R_x/1', 'autorouting', 'on');
    add_line(sub, 'Sin/1', 'R_y/1', 'autorouting', 'on');
    add_line(sub, 'R_x/1', 'Mux_CirclePos/1', 'autorouting', 'on');
    add_line(sub, 'R_y/1', 'Mux_CirclePos/2', 'autorouting', 'on');
    add_line(sub, 'Zero/1', 'Mux_CirclePos/3', 'autorouting', 'on');
    add_line(sub, 'P_Center/1', 'Add_Center/1', 'autorouting', 'on');
    add_line(sub, 'Mux_CirclePos/1', 'Add_Center/2', 'autorouting', 'on');

    add_line(sub, 'Add_Center/1', 'Sw_Pos/1', 'autorouting', 'on');
    add_line(sub, 'TrajMode/1',   'Sw_Pos/2', 'autorouting', 'on');
    add_line(sub, 'P_Setpoint/1', 'Sw_Pos/3', 'autorouting', 'on');
    add_line(sub, 'Sw_Pos/1',     'x_ref/1',  'autorouting', 'on');

    add_line(sub, 'Sin/1', 'Neg_Rw/1', 'autorouting', 'on');
    add_line(sub, 'Cos/1', 'Pos_Rw/1', 'autorouting', 'on');
    add_line(sub, 'Neg_Rw/1', 'Mux_CircleVel/1', 'autorouting', 'on');
    add_line(sub, 'Pos_Rw/1', 'Mux_CircleVel/2', 'autorouting', 'on');
    add_line(sub, 'Zero/1',   'Mux_CircleVel/3', 'autorouting', 'on');
    add_line(sub, 'Mux_CircleVel/1', 'Sw_Vel/1', 'autorouting', 'on');
    add_line(sub, 'TrajMode/1',      'Sw_Vel/2', 'autorouting', 'on');
    add_line(sub, 'ZeroVel/1',       'Sw_Vel/3', 'autorouting', 'on');
    add_line(sub, 'Sw_Vel/1',        'v_ref/1',  'autorouting', 'on');
end

function build_external_push_subsystem(sub, pos)
% 纯 Simulink 双 Step 脉冲：t=4.0~6.5s 施加 +X 方向 15 N 外部推力
    add_block('simulink/Ports & Subsystems/Subsystem', sub, 'Position', pos);
    Simulink.SubSystem.deleteContents(sub);

    add_block('simulink/Sources/Step', [sub '/Step_Start'], 'Position', [50, 50, 80, 80], 'Time', '4.0', 'Before', '0', 'After', '1');
    add_block('simulink/Sources/Step', [sub '/Step_End'],   'Position', [50, 120, 80, 150], 'Time', '6.5', 'Before', '0', 'After', '1');
    add_block('simulink/Math Operations/Sum',  [sub '/Pulse'],     'Position', [150, 75, 175, 105], 'Inputs', '+-');
    add_block('simulink/Math Operations/Gain', [sub '/Force_Vec'], 'Position', [230, 70, 310, 110], 'Gain', '[15; 0; 0]');
    add_block('simulink/Sinks/Out1', [sub '/f_ext'], 'Position', [370, 83, 400, 97]);

    add_line(sub, 'Step_Start/1', 'Pulse/1', 'autorouting', 'on');
    add_line(sub, 'Step_End/1',   'Pulse/2', 'autorouting', 'on');
    add_line(sub, 'Pulse/1',      'Force_Vec/1', 'autorouting', 'on');
    add_line(sub, 'Force_Vec/1',  'f_ext/1', 'autorouting', 'on');
end

function build_admittance_subsystem(sub, pos)
% 纯 Simulink 原生二阶导纳控制框图: M*dd_e + D*d_e + K*e = f_ext
% 支持 CtrlMode = 1 (基准固定阻尼) / 2 (改进自适应变阻尼)
    add_block('simulink/Ports & Subsystems/Subsystem', sub, 'Position', pos);
    Simulink.SubSystem.deleteContents(sub);

    add_block('simulink/Sources/In1', [sub '/x_ref'], 'Position', [30, 35, 60, 49]);
    add_block('simulink/Sources/In1', [sub '/v_ref'], 'Position', [30, 85, 60, 99]);
    add_block('simulink/Sources/In1', [sub '/f_ext'], 'Position', [30, 170, 60, 184]);

    add_block('simulink/Sinks/Out1', [sub '/x_c'],     'Position', [780, 45, 810, 59]);
    add_block('simulink/Sinks/Out1', [sub '/v_c'],     'Position', [780, 100, 810, 114]);
    add_block('simulink/Sinks/Out1', [sub '/delta_x'], 'Position', [780, 178, 810, 192]);

    % 主前向通道: Sum(f_ext - F_damp - F_spring) -> 1/M -> Integrator(e_vel) -> Integrator(e_pos, 限幅±0.15)
    add_block('simulink/Math Operations/Sum', [sub '/Sum_Force'], ...
        'Position', [180, 165, 210, 215], 'Inputs', '+--');
    add_block('simulink/Math Operations/Gain', [sub '/Inv_M'], ...
        'Position', [260, 170, 330, 210], 'Gain', '1/3.0');
    add_block('simulink/Continuous/Integrator', [sub '/Int_Vel'], ...
        'Position', [380, 175, 410, 205], 'InitialCondition', 'zeros(3,1)');
    add_block('simulink/Continuous/Integrator', [sub '/Int_Pos'], ...
        'Position', [490, 175, 520, 205], 'InitialCondition', 'zeros(3,1)', ...
        'LimitOutput', 'on', 'UpperSaturationLimit', '0.15', 'LowerSaturationLimit', '-0.15');

    % 刚度反馈支路: K * e_pos
    add_block('simulink/Math Operations/Gain', [sub '/Stiffness_K'], ...
        'Position', [360, 345, 430, 385], 'Gain', '180.0');

    % 阻尼反馈支路: 基准 D_base vs 改进自适应 D_base + 1.2*|f_ext| + 25*|e_vel|
    add_block('simulink/Sources/Constant', [sub '/D_base'], 'Position', [200, 250, 260, 275], 'Value', '[38;38;38]');
    add_block('simulink/Math Operations/Abs',  [sub '/Abs_F'], 'Position', [100, 290, 130, 315]);
    add_block('simulink/Math Operations/Gain', [sub '/K_f_adapt'], 'Position', [155, 288, 205, 318], 'Gain', '1.2');
    add_block('simulink/Math Operations/Abs',  [sub '/Abs_V'], 'Position', [100, 335, 130, 360]);
    add_block('simulink/Math Operations/Gain', [sub '/K_v_adapt'], 'Position', [155, 333, 205, 363], 'Gain', '25.0');
    add_block('simulink/Math Operations/Sum',  [sub '/Sum_D_adapt'], 'Position', [240, 285, 265, 335], 'Inputs', '+++');

    add_block('simulink/Sources/Constant', [sub '/CtrlMode'], 'Position', [240, 390, 280, 415], 'Value', '2');
    add_block('simulink/Signal Routing/Switch', [sub '/Sw_Damping'], ...
        'Position', [310, 270, 345, 315], 'Criteria', 'u2 > Threshold', 'Threshold', '1.5');
    add_block('simulink/Math Operations/Product', [sub '/Damp_Force'], ...
        'Position', [400, 265, 435, 305], 'Inputs', '**');

    % 输出合成: x_c = x_ref + e_pos, v_c = v_ref + e_vel
    add_block('simulink/Math Operations/Sum', [sub '/Add_x'], 'Position', [670, 35, 700, 65], 'Inputs', '++');
    add_block('simulink/Math Operations/Sum', [sub '/Add_v'], 'Position', [670, 90, 700, 120], 'Inputs', '++');

    % 连线
    add_line(sub, 'f_ext/1', 'Sum_Force/1', 'autorouting', 'on');
    add_line(sub, 'Sum_Force/1', 'Inv_M/1', 'autorouting', 'on');
    add_line(sub, 'Inv_M/1', 'Int_Vel/1', 'autorouting', 'on');
    add_line(sub, 'Int_Vel/1', 'Int_Pos/1', 'autorouting', 'on');

    add_line(sub, 'Int_Pos/1', 'Stiffness_K/1', 'autorouting', 'on');
    add_line(sub, 'Stiffness_K/1', 'Sum_Force/3', 'autorouting', 'on');

    add_line(sub, 'f_ext/1', 'Abs_F/1', 'autorouting', 'on');
    add_line(sub, 'Abs_F/1', 'K_f_adapt/1', 'autorouting', 'on');
    add_line(sub, 'Int_Vel/1', 'Abs_V/1', 'autorouting', 'on');
    add_line(sub, 'Abs_V/1', 'K_v_adapt/1', 'autorouting', 'on');
    add_line(sub, 'D_base/1',    'Sum_D_adapt/1', 'autorouting', 'on');
    add_line(sub, 'K_f_adapt/1', 'Sum_D_adapt/2', 'autorouting', 'on');
    add_line(sub, 'K_v_adapt/1', 'Sum_D_adapt/3', 'autorouting', 'on');

    add_line(sub, 'Sum_D_adapt/1', 'Sw_Damping/1', 'autorouting', 'on');
    add_line(sub, 'CtrlMode/1',    'Sw_Damping/2', 'autorouting', 'on');
    add_line(sub, 'D_base/1',      'Sw_Damping/3', 'autorouting', 'on');

    add_line(sub, 'Sw_Damping/1', 'Damp_Force/1', 'autorouting', 'on');
    add_line(sub, 'Int_Vel/1',    'Damp_Force/2', 'autorouting', 'on');
    add_line(sub, 'Damp_Force/1', 'Sum_Force/2', 'autorouting', 'on');

    add_line(sub, 'x_ref/1',  'Add_x/1', 'autorouting', 'on');
    add_line(sub, 'Int_Pos/1','Add_x/2', 'autorouting', 'on');
    add_line(sub, 'Add_x/1',  'x_c/1',   'autorouting', 'on');

    add_line(sub, 'v_ref/1',  'Add_v/1', 'autorouting', 'on');
    add_line(sub, 'Int_Vel/1','Add_v/2', 'autorouting', 'on');
    add_line(sub, 'Add_v/1',  'v_c/1',   'autorouting', 'on');

    add_line(sub, 'Int_Pos/1','delta_x/1', 'autorouting', 'on');
end

function build_identified_plant_subsystem(sub, pos)
% 纯 Simulink 原生三轴辨识传递函数模型: Demux -> 3x Transfer Fcn -> Mux
    add_block('simulink/Ports & Subsystems/Subsystem', sub, 'Position', pos);
    Simulink.SubSystem.deleteContents(sub);

    add_block('simulink/Sources/In1',  [sub '/x_c'],  'Position', [30, 120, 60, 134]);
    add_block('simulink/Sinks/Out1',   [sub '/p_ee'], 'Position', [420, 120, 450, 134]);

    % 先减 p_home 做增量响应，输出再加回 p_home（确保初始在 home 无阶跃突变）
    add_block('simulink/Sources/Constant', [sub '/P_Home'], 'Position', [30, 185, 115, 215], 'Value', '[-0.134; 0.492; 0.488]');
    add_block('simulink/Math Operations/Sum', [sub '/Sub_Home'], 'Position', [130, 115, 155, 145], 'Inputs', '+-');
    add_block('simulink/Signal Routing/Demux', [sub '/Demux3'], 'Position', [185, 60, 195, 200], 'Outputs', '3');

    add_block('simulink/Continuous/Transfer Fcn', [sub '/G_x'], 'Position', [230, 50, 305, 85],   'Numerator', '[120]', 'Denominator', '[1 16 120]');
    add_block('simulink/Continuous/Transfer Fcn', [sub '/G_y'], 'Position', [230, 110, 305, 145], 'Numerator', '[115]', 'Denominator', '[1 15.5 115]');
    add_block('simulink/Continuous/Transfer Fcn', [sub '/G_z'], 'Position', [230, 170, 305, 205], 'Numerator', '[95]',  'Denominator', '[1 14 95]');

    add_block('simulink/Signal Routing/Mux', [sub '/Mux3'], 'Position', [335, 60, 345, 200], 'Inputs', '3');
    add_block('simulink/Math Operations/Sum', [sub '/Add_Home'], 'Position', [375, 115, 400, 145], 'Inputs', '++');

    add_line(sub, 'x_c/1',      'Sub_Home/1', 'autorouting', 'on');
    add_line(sub, 'P_Home/1',   'Sub_Home/2', 'autorouting', 'on');
    add_line(sub, 'Sub_Home/1', 'Demux3/1',   'autorouting', 'on');
    add_line(sub, 'Demux3/1',   'G_x/1',      'autorouting', 'on');
    add_line(sub, 'Demux3/2',   'G_y/1',      'autorouting', 'on');
    add_line(sub, 'Demux3/3',   'G_z/1',      'autorouting', 'on');
    add_line(sub, 'G_x/1',      'Mux3/1',     'autorouting', 'on');
    add_line(sub, 'G_y/1',      'Mux3/2',     'autorouting', 'on');
    add_line(sub, 'G_z/1',      'Mux3/3',     'autorouting', 'on');
    add_line(sub, 'Mux3/1',     'Add_Home/1', 'autorouting', 'on');
    add_line(sub, 'P_Home/1',   'Add_Home/2', 'autorouting', 'on');
    add_line(sub, 'Add_Home/1', 'p_ee/1',     'autorouting', 'on');
end

function build_inner_torque_subsystem(sub, pos)
% 纯 Simulink 原生内环力矩控制框图：
%   CtrlMode = 1: 基准 PID 力矩内环 (无重力补偿)
%   CtrlMode = 2: 改进重力前馈补偿 CTC + PD 力矩内环
    add_block('simulink/Ports & Subsystems/Subsystem', sub, 'Position', pos);
    Simulink.SubSystem.deleteContents(sub);

    add_block('simulink/Sources/In1', [sub '/q_d'],   'Position', [30, 40, 60, 54]);
    add_block('simulink/Sources/In1', [sub '/dq_d'],  'Position', [30, 110, 60, 124]);
    add_block('simulink/Sources/In1', [sub '/tau_g'], 'Position', [30, 260, 60, 274]);
    add_block('simulink/Sources/In1', [sub '/q'],     'Position', [30, 70, 60, 84]);
    add_block('simulink/Sources/In1', [sub '/dq'],    'Position', [30, 140, 60, 154]);
    add_block('simulink/Sinks/Out1',  [sub '/tau_cmd'], 'Position', [650, 130, 680, 144]);

    % 误差 e_q = q_d - q, e_dq = dq_d - dq
    add_block('simulink/Math Operations/Sum', [sub '/Err_q'],  'Position', [120, 45, 145, 75],  'Inputs', '+-');
    add_block('simulink/Math Operations/Sum', [sub '/Err_dq'], 'Position', [120, 115, 145, 145], 'Inputs', '+-');

    % P, D, I 支路（考虑 100 Hz 网络闭环相位裕度，阻尼比 > 1、零振荡）
    add_block('simulink/Math Operations/Gain', [sub '/Kp'], 'Position', [210, 40, 290, 80],  'Gain', '[60;60;45;18;12;6]',     'Multiplication', 'Element-wise(K.*u)');
    add_block('simulink/Math Operations/Gain', [sub '/Kd'], 'Position', [210, 110, 290, 150], 'Gain', '[12;12;8;2.5;1.8;0.8]',   'Multiplication', 'Element-wise(K.*u)');
    add_block('simulink/Continuous/Integrator', [sub '/Int_eq'], 'Position', [200, 180, 230, 210], ...
        'InitialCondition', 'zeros(6,1)', 'LimitOutput', 'on', 'UpperSaturationLimit', '0.3', 'LowerSaturationLimit', '-0.3');
    add_block('simulink/Math Operations/Gain', [sub '/Ki'], 'Position', [265, 175, 345, 215], 'Gain', '[15;15;12;4;3;1.5]',      'Multiplication', 'Element-wise(K.*u)');

    % PD 合力矩
    add_block('simulink/Math Operations/Sum', [sub '/Sum_PD'],  'Position', [360, 75, 385, 115], 'Inputs', '++');
    % 基准 PID = PD + I
    add_block('simulink/Math Operations/Sum', [sub '/Sum_PID'], 'Position', [430, 165, 455, 205], 'Inputs', '++');
    % 改进 CTC = PD + tau_g
    add_block('simulink/Math Operations/Sum', [sub '/Sum_CTC'], 'Position', [430, 85, 455, 125], 'Inputs', '++');

    % 模式切换 Switch + 真实关节力矩限幅 Saturation
    add_block('simulink/Sources/Constant', [sub '/CtrlMode'], 'Position', [430, 235, 470, 260], 'Value', '2');
    add_block('simulink/Signal Routing/Switch', [sub '/Sw_Inner'], ...
        'Position', [505, 115, 540, 160], 'Criteria', 'u2 > Threshold', 'Threshold', '1.5');
    add_block('simulink/Discontinuities/Saturation', [sub '/Torque_Sat'], ...
        'Position', [580, 120, 615, 155], ...
        'UpperLimit', '[150;150;150;28;28;28]', 'LowerLimit', '[-150;-150;-150;-28;-28;-28]');

    % 连线
    add_line(sub, 'q_d/1',  'Err_q/1',  'autorouting', 'on');
    add_line(sub, 'q/1',    'Err_q/2',  'autorouting', 'on');
    add_line(sub, 'dq_d/1', 'Err_dq/1', 'autorouting', 'on');
    add_line(sub, 'dq/1',   'Err_dq/2', 'autorouting', 'on');

    add_line(sub, 'Err_q/1',  'Kp/1',     'autorouting', 'on');
    add_line(sub, 'Err_dq/1', 'Kd/1',     'autorouting', 'on');
    add_line(sub, 'Err_q/1',  'Int_eq/1', 'autorouting', 'on');
    add_line(sub, 'Int_eq/1', 'Ki/1',     'autorouting', 'on');

    add_line(sub, 'Kp/1',     'Sum_PD/1',  'autorouting', 'on');
    add_line(sub, 'Kd/1',     'Sum_PD/2',  'autorouting', 'on');
    add_line(sub, 'Sum_PD/1', 'Sum_CTC/1', 'autorouting', 'on');
    add_line(sub, 'tau_g/1',  'Sum_CTC/2', 'autorouting', 'on');
    add_line(sub, 'Sum_PD/1', 'Sum_PID/1', 'autorouting', 'on');
    add_line(sub, 'Ki/1',     'Sum_PID/2', 'autorouting', 'on');

    add_line(sub, 'Sum_CTC/1',  'Sw_Inner/1',   'autorouting', 'on');
    add_line(sub, 'CtrlMode/1', 'Sw_Inner/2',   'autorouting', 'on');
    add_line(sub, 'Sum_PID/1',  'Sw_Inner/3',   'autorouting', 'on');
    add_line(sub, 'Sw_Inner/1', 'Torque_Sat/1', 'autorouting', 'on');
    add_line(sub, 'Torque_Sat/1','tau_cmd/1',   'autorouting', 'on');
end

function set_mlfcn_script(blk_path, code_str)
    rt = sfroot;
    ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk_path);
    ch.Script = code_str;
end

function configure_cn_scope(blk_path, titles, ylabels)
% 配置 Simulink 示波器为中文标题、中文纵轴、图例与多通道分屏显示
    n = numel(titles);
    sc = get_param(blk_path, 'ScopeConfiguration');
    sc.NumInputPorts = num2str(n);
    sc.LayoutDimensions = [n, 1];
    sc.ShowLegend = true;
    sc.OpenAtSimulationStart = false;
    for i = 1:n
        sc.ActiveDisplay = i;
        sc.Title  = titles{i};
        sc.YLabel = ylabels{i};
        sc.ShowGrid = true;
    end
end

function add_cn_annotation(mdl_name, pos_xy, text_str)
% 在 Simulink 画布上添加醒目的中文说明注释框
    ann = Simulink.Annotation(mdl_name, text_str);
    ann.Position = pos_xy;
    ann.HorizontalAlignment = 'left';
    ann.FontSize = 10;
    ann.BackgroundColor = 'lightBlue';
    ann.DropShadow = 'on';
end
