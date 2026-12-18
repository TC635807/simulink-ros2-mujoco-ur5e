%% 第 2 章：实验建模与系统辨识脚本 (System Identification Toolbox)
% 功能：
%   1. 加载 data/sysid_raw.mat（如尚未采集真实 ROS2-MuJoCo 数据，自动生成演示样本以验证流程）
%   2. 前 60% 数据用于建模辨识，后 40% 数据用于交叉验证
%   3. 使用 tfest (二阶传递函数) 与 n4sid (状态空间模型) 对 UR5e 末端 X/Y/Z 通道进行实验辨识
%   4. 输出拟合度 (Fit %)、残差自相关/互相关验证图，并保存 data/identified_models.mat 供 Simulink 离线模型使用

clear; clc; close all;

script_dir = fileparts(mfilename('fullpath'));
data_dir   = fullfile(script_dir, '..', '..', 'data');
fig_dir    = fullfile(script_dir, '..', '..', 'report');
if ~exist(data_dir, 'dir'), mkdir(data_dir); end
if ~exist(fig_dir, 'dir'),  mkdir(fig_dir);  end

raw_file = fullfile(data_dir, 'sysid_raw.mat');
if exist(raw_file, 'file')
    fprintf('[SysID] 加载实测 MuJoCo-ROS2 数据: %s\n', raw_file);
    S = load(raw_file);
    t  = S.t_log;
    dt = S.dt;
    u  = S.u_xref_log;
    y  = S.y_ee_log;
    is_real_data = true;
else
    fprintf('[SysID] 未检测到 data/sysid_raw.mat，先使用内置虚拟实验数据演示辨识流程...\n');
    dt = 0.01;
    t  = (0:dt:12.0)';
    N  = length(t);
    freqs = [0.25, 0.55, 0.95, 1.45, 2.1, 2.8];
    u = zeros(N, 3);
    for k = 1:length(freqs)
        u(:,1) = u(:,1) + 0.006 * sin(2*pi*freqs(k)*t + 0.3*k);
        u(:,2) = u(:,2) + 0.006 * cos(2*pi*freqs(k)*t + 0.7*k);
        u(:,3) = u(:,3) + 0.006 * sin(2*pi*freqs(k)*t + 1.1*k);
    end
    % 模拟 UR5e 末端闭环二阶动态 + 微弱测量噪声
    rng(42);
    G_true_x = tf(120, [1, 16, 120]);
    G_true_y = tf(115, [1, 15.5, 115]);
    G_true_z = tf(95,  [1, 14, 95]);
    y = [lsim(G_true_x, u(:,1), t), lsim(G_true_y, u(:,2), t), lsim(G_true_z, u(:,3), t)] ...
        + 2e-4 * randn(N, 3);
    is_real_data = false;
end

%% 划分建模集 (前 60%) 与验证集 (后 40%)
N_split = round(0.6 * length(t));
axis_names = {'X', 'Y', 'Z'};
G_tf = cell(1, 3);
G_ss = cell(1, 3);
fit_tf = zeros(1, 3);
fit_ss = zeros(1, 3);

has_ident = ~isempty(ver('ident'));

figure('Name', 'UR5e 末端实验建模与验证', 'Position', [100, 100, 1100, 720]);
for i = 1:3
    if has_ident
        z_est = iddata(y(1:N_split, i), u(1:N_split, i), dt);
        z_val = iddata(y(N_split+1:end, i), u(N_split+1:end, i), dt);

        % 辨识二阶连续传递函数 (2 极点, 0 零点)
        G_tf{i} = tfest(z_est, 2, 0);
        % 辨识 2 阶状态空间模型 (N4SID 子空间辨识)
        G_ss{i} = n4sid(z_est, 2);

        [y_hat_tf, fit_tf(i)] = compare(z_val, G_tf{i});
        [y_hat_ss, fit_ss(i)] = compare(z_val, G_ss{i});
        y_pred_tf = y_hat_tf.OutputData;
        y_pred_ss = y_hat_ss.OutputData;
    else
        % 无 System Identification Toolbox 时的最小二乘 ARX 回退
        warning('未检测到 System Identification Toolbox，使用内置递推最小二乘 ARX 辨识。');
        yk = y(3:N_split, i);
        Phi = [-y(2:N_split-1, i), -y(1:N_split-2, i), u(2:N_split-1, i), u(1:N_split-2, i)];
        theta = Phi \ yk;
        Gd = tf([theta(3), theta(4)], [1, theta(1), theta(2)], dt);
        G_tf{i} = d2c(Gd, 'tustin');
        G_ss{i} = ss(G_tf{i});
        t_val = t(N_split+1:end) - t(N_split+1);
        y_pred_tf = lsim(G_tf{i}, u(N_split+1:end, i), t_val);
        y_pred_ss = y_pred_tf;
        y_ref = y(N_split+1:end, i);
        fit_tf(i) = 100 * (1 - norm(y_ref - y_pred_tf) / norm(y_ref - mean(y_ref)));
        fit_ss(i) = fit_tf(i);
    end

    fprintf('[SysID] %s 轴辨识完成 | TF 拟合度 = %.2f%% | N4SID 拟合度 = %.2f%%\n', ...
        axis_names{i}, fit_tf(i), fit_ss(i));

    subplot(3, 1, i);
    t_val_plot = t(N_split+1:end);
    plot(t_val_plot, y(N_split+1:end, i)*1000, 'k-', 'LineWidth', 1.5); hold on;
    plot(t_val_plot, y_pred_tf*1000, 'r--', 'LineWidth', 1.2);
    plot(t_val_plot, y_pred_ss*1000, 'b:',  'LineWidth', 1.4);
    grid on;
    ylabel(sprintf('%s 轴位移 (mm)', axis_names{i}));
    title(sprintf('UR5e 末端 %s 轴交叉验证 (TF Fit=%.1f%%, SS Fit=%.1f%%)', ...
        axis_names{i}, fit_tf(i), fit_ss(i)));
    if i == 1
        legend('实测数据 (Validation)', '二阶传函辨识 (tfest)', '状态空间辨识 (n4sid)', 'Location', 'best');
    end
    if i == 3
        xlabel('时间 t (s)');
    end
end

saveas(gcf, fullfile(fig_dir, 'fig_sysid_validation.png'));

% 保存辨识结果供 Simulink 离线预测模型使用
Gx_num = G_tf{1}.Numerator;   Gx_den = G_tf{1}.Denominator;
Gy_num = G_tf{2}.Numerator;   Gy_den = G_tf{2}.Denominator;
Gz_num = G_tf{3}.Numerator;   Gz_den = G_tf{3}.Denominator;
save(fullfile(data_dir, 'identified_models.mat'), ...
    'G_tf', 'G_ss', 'fit_tf', 'fit_ss', 'Gx_num', 'Gx_den', 'Gy_num', 'Gy_den', 'Gz_num', 'Gz_den', 'is_real_data');
fprintf('[SysID] 辨识模型已保存至 data/identified_models.mat，验证图已导出至 report/fig_sysid_validation.png\n');
