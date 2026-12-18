function run_win_relay_daemon()
% RUN_WIN_RELAY_DAEMON  独立进程运行的 Windows ROS 2 <-> WSL2 双向 TCP 透传守护进程
% 说明：
%   必须独立于 Simulink 进程运行，避免 Simulink 运行时独占 MATLAB 主线程导致回调卡死。
%   由 start_all.bat 自动拉起，也可单独执行：
%     matlab -sd D:\ROS2simulink\matlab_control -batch "run_win_relay_daemon"

    setenv('ROS_DOMAIN_ID', '42');
    TCP_PORT = 55100;

    node    = ros2node('/win_ros2_tcp_relay', 42);
    pub_js  = ros2publisher(node, '/ur5e/joint_states', 'sensor_msgs/JointState');
    pub_wr  = ros2publisher(node, '/ur5e/ee_wrench',    'geometry_msgs/WrenchStamped');
    pub_tgt = ros2publisher(node, '/ur5e/target_pose',  'geometry_msgs/PoseStamped');

    msg_js  = ros2message(pub_js);
    msg_js.name = {'shoulder_pan_joint';'shoulder_lift_joint';'elbow_joint';'wrist_1_joint';'wrist_2_joint';'wrist_3_joint'};
    msg_wr  = ros2message(pub_wr);
    msg_wr.header.frame_id = 'world';
    msg_tgt = ros2message(pub_tgt);
    msg_tgt.header.frame_id = 'world';
    msg_tgt.pose.orientation.w = 1.0;

    srv = tcpserver('127.0.0.1', TCP_PORT, 'Timeout', 0.2);

    tx_logged = false;
    function cb_torque(m)
        if numel(m.data) < 6 || ~isvalid(srv) || ~srv.Connected
            return;
        end
        try
            tau6 = double(m.data(1:6));
            write(srv, typecast(tau6(:), 'uint8'), 'uint8');
            if ~tx_logged
                tx_logged = true;
                fprintf('[WinRelayDaemon] 已向 WSL2 下发 Simulink 首帧力矩: tau1..3=[%.2f, %.2f, %.2f] N·m\n', ...
                    tau6(1), tau6(2), tau6(3));
            end
        catch
        end
    end

    sub_tau = ros2subscriber(node, '/ur5e/torque_cmd', 'std_msgs/Float64MultiArray', @cb_torque); %#ok<NASGU>
    fprintf('[WinRelayDaemon] 独立双向 TCP<->ROS2 透传进程已启动 (Domain=42, TCP=127.0.0.1:%d)\n', TCP_PORT);

    rx_logged = false;
    while true
        if isvalid(srv) && srv.Connected
            avail = srv.NumBytesAvailable;
            if avail >= 144
                n_frames = floor(avail / 144);
                try
                    raw_all = read(srv, n_frames * 144, 'uint8');
                    last_u8 = uint8(raw_all(end-143:end));
                    vals = typecast(last_u8, 'double');

                    msg_js.position = double(vals(1:6));
                    msg_js.velocity = double(vals(7:12));
                    msg_js.effort   = zeros(6, 1);
                    send(pub_js, msg_js);

                    msg_wr.wrench.force.x = double(vals(13));
                    msg_wr.wrench.force.y = double(vals(14));
                    msg_wr.wrench.force.z = double(vals(15));
                    send(pub_wr, msg_wr);

                    msg_tgt.pose.position.x = double(vals(16));
                    msg_tgt.pose.position.y = double(vals(17));
                    msg_tgt.pose.position.z = double(vals(18));
                    send(pub_tgt, msg_tgt);

                    if ~rx_logged
                        rx_logged = true;
                        fprintf('[WinRelayDaemon] 已连通 WSL2 MuJoCo 首帧状态 (q1=%.3f rad, target=[%.3f, %.3f, %.3f])\n', ...
                            vals(1), vals(16), vals(17), vals(18));
                    end
                catch
                end
            end
        else
            if rx_logged
                rx_logged = false;
                tx_logged = false;
                fprintf('[WinRelayDaemon] WSL2 连接断开，等待重连...\n');
            end
        end
        pause(0.005); % 200 Hz 轮询，同时让出事件循环及时触发 cb_torque 回调
    end
end
