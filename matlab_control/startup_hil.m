%% 一键启动入口脚本（打开 Simulink 联仿框图；透传桥由独立进程 run_win_relay_daemon 负责）
function startup_hil(auto_run)
    if nargin < 1, auto_run = false; end

    ctrl_root = fileparts(mfilename('fullpath'));
    setenv('ROS_DOMAIN_ID', '42');
    addpath(genpath(ctrl_root));
    cd(ctrl_root);

    run(fullfile(ctrl_root, '03_controllers', 'init_params.m'));

    slx_path = fullfile(ctrl_root, '04_simulink', 'ur5e_admittance_ros2_hil.slx');
    open_system(slx_path);

    if auto_run
        pause(1.5);
        set_param('ur5e_admittance_ros2_hil', 'SimulationCommand', 'start');
    end
end
