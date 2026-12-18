%% 实验建模数据采集脚本（MATLAB ROS 2 -> MuJoCo UR5e）
% 说明：
%   1. 先在终端启动 MuJoCo 桥接节点：./run_sim.sh realtime 100
%   2. 运行本脚本，在 home 位姿附近施加安全的闭环 PRBS/多正弦激励
%   3. 自动采集 (t, q, dq, tau_cmd, ee_pos, ee_wrench) 并保存至 data/sysid_raw.mat
%   4. 运行 run_sysid.m 完成第 2 章系统辨识与模型验证

clear; clc;
run(fullfile(fileparts(mfilename('fullpath')), '..', '03_controllers', 'init_params.m'));

%% 初始化 ROS 2 节点与通信接口
node = ros2node('/matlab_sysid_collector');
sub_js = ros2subscriber(node, '/ur5e/joint_states', 'sensor_msgs/JointState');
sub_ee = ros2subscriber(node, '/ur5e/ee_pose', 'geometry_msgs/PoseStamped');
pub_tau = ros2publisher(node, '/ur5e/torque_cmd', 'std_msgs/Float64MultiArray');
msg_tau = ros2message(pub_tau);

fprintf('[SysID] 等待 MuJoCo 节点 /ur5e/joint_states 数据...\n');
js0 = receive(sub_js, 5.0);
fprintf('[SysID] 连接成功！开始采集 12 秒激励实验数据...\n');

%% 激励信号设计：在安全闭环基础上叠加伪随机/多正弦末端位置激励
dt = cfg.dt;
N = round(12.0 / dt);
t_log      = (0:N-1)' * dt;
u_xref_log = zeros(N, 3);    % 输入：末端参考位置增量 (m)
y_ee_log   = zeros(N, 3);    % 输出：末端实际位置增量 (m)
tau_log    = zeros(N, 6);    % 关节力矩 (N·m)
q_log      = zeros(N, 6);    % 关节位置 (rad)
dq_log     = zeros(N, 6);    % 关节速度 (rad/s)

% 生成带宽覆盖 0.2~3 Hz 的多正弦激励（安全、平滑、信噪比高）
freqs = [0.25, 0.55, 0.95, 1.45, 2.1, 2.8];
phases = [0.2, 1.1, 2.3, 0.7, 1.9, 2.8];
amp = 0.035; % 3.5 cm 幅值
u_exc = zeros(N, 3);
for k = 1:length(freqs)
    u_exc(:, 1) = u_exc(:, 1) + (amp/length(freqs)) * sin(2*pi*freqs(k)*t_log + phases(k));
    u_exc(:, 2) = u_exc(:, 2) + (amp/length(freqs)) * cos(2*pi*freqs(k)*t_log + 0.5*phases(k));
    u_exc(:, 3) = u_exc(:, 3) + (amp/length(freqs)) * sin(2*pi*freqs(k)*t_log + 1.3*phases(k));
end

q_d = cfg.q_home;
rate_obj = ros2rate(node, round(1/dt));
reset(rate_obj);

for k = 1:N
    js = sub_js.LatestMessage;
    ee = sub_ee.LatestMessage;
    if isempty(js) || isempty(ee)
        waitfor(rate_obj);
        continue;
    end
    q  = double(js.position(1:6)); q = q(:);
    dq = double(js.velocity(1:6)); dq = dq(:);
    p_meas = [ee.pose.position.x; ee.pose.position.y; ee.pose.position.z];

    % 当前期望末端位置 = p_home + 激励信号
    p_ref = cfg.p_home + u_exc(k, :)';
    [p_fk, R_fk, J, tau_g] = ur5e_fk_jac_grav(q);

    % DLS IK 生成关节期望
    e_pos = p_ref - p_fk;
    e_rot = 0.5 * (cross(R_fk(:,1), cfg.R_home(:,1)) + ...
                   cross(R_fk(:,2), cfg.R_home(:,2)) + ...
                   cross(R_fk(:,3), cfg.R_home(:,3)));
    v_des = [cfg.ik_kp_pos * e_pos; cfg.ik_kp_rot * e_rot];
    J_pinv = J' / (J * J' + (cfg.ik_lambda^2) * eye(6));
    dq_d = J_pinv * v_des;
    q_d = q_d + dq_d * dt;

    % 发送力矩（含重力补偿，保证辨识实验平稳安全）
    tau = tau_g + cfg.kp_joint .* (q_d - q) + cfg.kd_joint .* (dq_d - dq);
    tau = max(min(tau, cfg.tau_limit), -cfg.tau_limit);

    msg_tau.data = tau';
    send(pub_tau, msg_tau);

    u_xref_log(k, :) = u_exc(k, :);
    y_ee_log(k, :)   = (p_meas - cfg.p_home)';
    tau_log(k, :)    = tau';
    q_log(k, :)      = q';
    dq_log(k, :)     = dq';

    waitfor(rate_obj);
end

%% 保存数据供 run_sysid.m 使用
out_dir = fullfile(fileparts(mfilename('fullpath')), '..', '..', 'data');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end
save_path = fullfile(out_dir, 'sysid_raw.mat');
save(save_path, 't_log', 'dt', 'u_xref_log', 'y_ee_log', 'tau_log', 'q_log', 'dq_log', 'cfg');
fprintf('[SysID] 采集完成！数据已保存至: %s\n', save_path);
