function [p_ee, R_ee, J, tau_g] = ur5e_fk_jac_grav(q)
% UR5E_FK_JAC_GRAV  精确匹配 ur5e_torque.xml 的正运动学、6x6几何雅可比与重力补偿力矩
%   [p_ee, R_ee, J, tau_g] = ur5e_fk_jac_grav(q)
%
% 输入:
%   q     : 6x1 关节角向量 (rad)
% 输出:
%   p_ee  : 3x1 末端 attachment_site 世界系位置 (m)
%   R_ee  : 3x3 末端 attachment_site 世界系旋转矩阵
%   J     : 6x6 几何雅可比矩阵 [J_v; J_w] (世界系)
%   tau_g : 6x1 抵消重力所需的关节前馈力矩 (N·m)
%
% 说明:
%   参数直接逐项提取自 assets/ur5e/ur5e_torque.xml，支持 Simulink %#codegen。
%#codegen

q = double(q(:));

% 各连杆相对父连杆的固定平移与固定旋转 (完全对应 ur5e_torque.xml)
% base: quat=[0, 0, 0, -1] -> Rz(pi)
R_base = [-1, 0, 0; 0, -1, 0; 0, 0, 1];
p_base = [0; 0; 0];

% 固定旋转矩阵
Ry90 = [0, 0, 1; 0, 1, 0; -1, 0, 0];     % quat=[1,0,1,0]/sqrt(2) (+90 deg about Y)
Rxm90 = [1, 0, 0; 0, 0, 1; 0, -1, 0];    % quat=[-1,1,0,0]/sqrt(2) (-90 deg about X)
I3 = eye(3);

% 6 个关节的局部偏移、固定旋转、关节转轴(局部系)、连杆质量与局部质心
p_off = [ ...
    0,      0,      0,     0,     0,     0;
    0,      0.138, -0.131, 0,     0.127, 0;
    0.163,  0,      0.425, 0.392, 0,     0.100];

R_fix = zeros(3, 3, 6);
R_fix(:,:,1) = I3;
R_fix(:,:,2) = Ry90;
R_fix(:,:,3) = I3;
R_fix(:,:,4) = Ry90;
R_fix(:,:,5) = I3;
R_fix(:,:,6) = I3;

% 局部关节轴: [z, y, y, y, z, y]
axis_local = [ ...
    0, 0, 0, 0, 0, 0;
    0, 1, 1, 1, 0, 1;
    1, 0, 0, 0, 1, 0];

masses = [3.7, 8.393, 2.275, 1.219, 1.219, 0.1889];
com_local = [ ...
    0, 0,      0,     0,     0,   0;
    0, 0,      0,     0.127, 0,   0.0771683;
    0, 0.2125, 0.196, 0,     0.1, 0];

% 递推正运动学
R_cur = R_base;
p_cur = p_base;

p_joint = zeros(3, 6);
z_joint = zeros(3, 6);
p_com   = zeros(3, 6);

for i = 1:6
    p_cur = p_cur + R_cur * p_off(:, i);
    R_pre = R_cur * R_fix(:, :, i);
    % 绕局部轴旋转 q(i)
    R_q = rot_axis(axis_local(:, i), q(i));
    R_cur = R_pre * R_q;

    p_joint(:, i) = p_cur;
    z_joint(:, i) = R_pre * axis_local(:, i);
    p_com(:, i)   = p_cur + R_cur * com_local(:, i);
end

% 末端 attachment_site: pos=[0, 0.1, 0], quat=[-1, 1, 0, 0]
p_ee = p_cur + R_cur * [0; 0.1; 0];
R_ee = R_cur * Rxm90;

% 6x6 几何雅可比
J = zeros(6, 6);
for i = 1:6
    zi = z_joint(:, i);
    J(1:3, i) = cross(zi, p_ee - p_joint(:, i));
    J(4:6, i) = zi;
end

% 解析重力补偿力矩: tau_g(i) = -sum_{k=i..6} m_k * g_world' * (z_i x (p_com_k - p_joint_i))
g_world = [0; 0; -9.81];
tau_g = zeros(6, 1);
for i = 1:6
    zi = z_joint(:, i);
    pi_j = p_joint(:, i);
    acc = 0.0;
    for k = i:6
        Jv_ik = cross(zi, p_com(:, k) - pi_j);
        acc = acc - masses(k) * (g_world' * Jv_ik);
    end
    tau_g(i) = acc;
end

end

function R = rot_axis(ax, theta)
% 绕单位坐标轴 ax (y 或 z) 旋转 theta
c = cos(theta);
s = sin(theta);
if ax(3) > 0.5
    R = [c, -s, 0; s, c, 0; 0, 0, 1];
else
    R = [c, 0, s; 0, 1, 0; -s, 0, c];
end
end
