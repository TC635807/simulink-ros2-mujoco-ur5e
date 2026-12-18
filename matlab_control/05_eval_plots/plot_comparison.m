%% 第 3 章：基准方案 vs 改进方案性能对比绘图脚本（纯原生 Simulink 版）
% 通过直接修改 Simulink 原生 Constant 模块 Admittance_Outer_Loop/CtrlMode 完成基准与改进对比

clear; clc; close all;
script_dir = fileparts(mfilename('fullpath'));
sim_dir    = fullfile(script_dir, '..', '04_simulink');
fig_dir    = fullfile(script_dir, '..', '..', 'report');
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end
addpath(genpath(fullfile(script_dir, '..')));

mdl = 'ur5e_admittance_offline_mil';
load_system(fullfile(sim_dir, [mdl '.slx']));

% 1. 运行基准方案 (CtrlMode = 1: 固定阻尼导纳)
set_param([mdl '/Admittance_Outer_Loop/CtrlMode'], 'Value', '1');
out_base = sim(mdl);
t = out_base.tout;
xref = squeeze(out_base.mil_x_ref.Data);
if size(xref, 1) == 3, xref = xref'; end
p_base = squeeze(out_base.mil_p_ee.Data);
if size(p_base, 1) == 3, p_base = p_base'; end
f_ext = squeeze(out_base.mil_f_ext.Data);
if size(f_ext, 1) == 3, f_ext = f_ext'; end

% 2. 运行改进方案 (CtrlMode = 2: 自适应变阻尼导纳)
set_param([mdl '/Admittance_Outer_Loop/CtrlMode'], 'Value', '2');
out_imp = sim(mdl);
p_imp = squeeze(out_imp.mil_p_ee.Data);
if size(p_imp, 1) == 3, p_imp = p_imp'; end

close_system(mdl, 0);

%% 计算定量性能指标
idx_free = t < 4.0;
err_base_free = vecnorm(p_base(idx_free,:) - xref(idx_free,:), 2, 2);
err_imp_free  = vecnorm(p_imp(idx_free,:)  - xref(idx_free,:), 2, 2);
rmse_base = sqrt(mean(err_base_free.^2)) * 1000;
rmse_imp  = sqrt(mean(err_imp_free.^2)) * 1000;

dx_base = (p_base(:,1) - xref(:,1)) * 1000;
dx_imp  = (p_imp(:,1)  - xref(:,1)) * 1000;
idx_rebound = t > 6.5;
rebound_overshoot_base = abs(min(dx_base(idx_rebound)));
rebound_overshoot_imp  = abs(min(dx_imp(idx_rebound)));

fprintf('================ 纯 Simulink 性能定量对比 ================\n');
fprintf('自由跟踪 RMSE:      基准 = %.2f mm | 改进 = %.2f mm\n', rmse_base, rmse_imp);
fprintf('撤力回弹反向超调:   基准 = %.2f mm | 改进 = %.2f mm\n', rebound_overshoot_base, rebound_overshoot_imp);
fprintf('==========================================================\n');

%% 图 1：3D 轨迹对比
figure('Name', '3D Trajectory Comparison', 'Position', [80, 80, 760, 560]);
plot3(xref(:,1)*1000, xref(:,2)*1000, xref(:,3)*1000, 'g--', 'LineWidth', 1.8); hold on;
plot3(p_base(:,1)*1000, p_base(:,2)*1000, p_base(:,3)*1000, 'r-', 'LineWidth', 1.3);
plot3(p_imp(:,1)*1000, p_imp(:,2)*1000, p_imp(:,3)*1000, 'b-', 'LineWidth', 1.6);
grid on; axis equal;
xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
title('UR5e 末端自由空间画圆跟踪与外部推力柔顺退让 3D 轨迹对比');
legend('期望参考轨迹 x_{ref}', '基准固定导纳', '改进变阻尼导纳', 'Location', 'best');
view(35, 28);
saveas(gcf, fullfile(fig_dir, 'fig_track_3d.png'));

%% 图 2：推力作用下的柔顺退让与回弹曲线
figure('Name', 'Admittance Yield and Rebound', 'Position', [120, 120, 920, 560]);
subplot(2,1,1);
plot(t, f_ext(:,1), 'k-', 'LineWidth', 1.6); grid on;
ylabel('外部推力 F_x (N)');
title('人为外部推力脉冲输入 (t = 4.0 ~ 6.5 s, +15 N)');

subplot(2,1,2);
plot(t, dx_base, 'r--', 'LineWidth', 1.5); hold on;
plot(t, dx_imp,  'b-',  'LineWidth', 1.6);
yline(0, 'k:', 'LineWidth', 1.0);
grid on;
xlabel('时间 t (s)'); ylabel('X 向柔顺偏移 \Delta x (mm)');
title(sprintf('柔顺退让与回弹响应对比 (撤力反向超调: 基准 %.1f mm -> 改进 %.1f mm)', ...
    rebound_overshoot_base, rebound_overshoot_imp));
legend('基准固定导纳', '改进变阻尼导纳', 'Location', 'best');
saveas(gcf, fullfile(fig_dir, 'fig_admit_rebound.png'));

fprintf('[Plot] 对比图已导出至 %s\n', fig_dir);
