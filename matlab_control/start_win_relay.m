function relay = start_win_relay()
% START_WIN_RELAY  在当前 MATLAB 会话后台启动双向 TCP <-> ROS 2 透传桥 (100 Hz)
% 用法：
%   relay = start_win_relay();   % 启动后台透传（Simulink 可直接点 Run）
%   stop_win_relay();            % 停止透传并释放端口

    stop_win_relay();
    setenv('ROS_DOMAIN_ID', '42');

    % 若当前工作目录含中文，自动切到纯 ASCII 目录以防 MATLAB ROS 2 发现失效
    if any(double(pwd) > 127)
        ascii_dir = fullfile(tempdir, 'ur5e_ros2_work');
        if ~exist(ascii_dir, 'dir'), mkdir(ascii_dir); end
        cd(ascii_dir);
    end

    TCP_PORT = 55100;

    st.node    = ros2node('/win_ros2_udp_relay', 42);
    st.pub_js  = ros2publisher(st.node, '/ur5e/joint_states', 'sensor_msgs/JointState');
    st.pub_wr  = ros2publisher(st.node, '/ur5e/ee_wrench',    'geometry_msgs/WrenchStamped');
    st.pub_tgt = ros2publisher(st.node, '/ur5e/target_pose',  'geometry_msgs/PoseStamped');

    st.msg_js  = ros2message(st.pub_js);
    st.msg_js.name = {'shoulder_pan_joint';'shoulder_lift_joint';'elbow_joint';'wrist_1_joint';'wrist_2_joint';'wrist_3_joint'};
    st.msg_wr  = ros2message(st.pub_wr);
    st.msg_wr.header.frame_id = 'world';
    st.msg_tgt = ros2message(st.pub_tgt);
    st.msg_tgt.header.frame_id = 'world';
    st.msg_tgt.pose.orientation.w = 1.0;

    % 使用 MATLAB 原生 tcpserver 等待 WSL2 主动连入（自动支持断线重连，单条连接双向通信）
    st.srv = tcpserver('127.0.0.1', TCP_PORT, 'Timeout', 0.2);
    st.first_rx_logged = false;
    st.first_tx_logged = false;

    setappdata(0, 'UR5E_WIN_RELAY_STATE', st);

    % 订阅 Simulink 的 /ur5e/torque_cmd，收到后立即经同一条 TCP 连接回传给 WSL2
    st.sub_tau = ros2subscriber(st.node, '/ur5e/torque_cmd', 'std_msgs/Float64MultiArray', ...
        @(m) forward_torque(m));
    setappdata(0, 'UR5E_WIN_RELAY_STATE', st);

    tmr = timer( ...
        'Name', 'UR5e_Win_ROS2_Relay_Timer', ...
        'ExecutionMode', 'fixedSpacing', ...
        'Period', 0.01, ...
        'BusyMode', 'drop', ...
        'TimerFcn', @(~,~) relay_tick());
    setappdata(0, 'UR5E_WIN_RELAY_TIMER', tmr);
    start(tmr);

    relay = st;
    fprintf('[WinRelay] 双向 TCP<->ROS2 透传服务端已启动 (Domain=42, TCP=127.0.0.1:%d)\n', TCP_PORT);
end

function relay_tick()
    st = getappdata(0, 'UR5E_WIN_RELAY_STATE');
    if isempty(st) || ~isvalid(st.srv) || ~st.srv.Connected
        return;
    end

    % 读取已到达的所有完整 144 字节状态帧，只发布最新一帧保证零延迟
    avail = st.srv.NumBytesAvailable;
    if avail < 144, return; end

    n_frames = floor(avail / 144);
    try
        raw_all = read(st.srv, n_frames * 144, 'uint8');
    catch
        return;
    end
    last_u8 = uint8(raw_all(end-143:end));
    vals = typecast(last_u8, 'double');

    st.msg_js.position = double(vals(1:6));
    st.msg_js.velocity = double(vals(7:12));
    st.msg_js.effort   = zeros(6, 1);
    send(st.pub_js, st.msg_js);

    st.msg_wr.wrench.force.x = double(vals(13));
    st.msg_wr.wrench.force.y = double(vals(14));
    st.msg_wr.wrench.force.z = double(vals(15));
    send(st.pub_wr, st.msg_wr);

    st.msg_tgt.pose.position.x = double(vals(16));
    st.msg_tgt.pose.position.y = double(vals(17));
    st.msg_tgt.pose.position.z = double(vals(18));
    send(st.pub_tgt, st.msg_tgt);

    if ~st.first_rx_logged
        st.first_rx_logged = true;
        setappdata(0, 'UR5E_WIN_RELAY_STATE', st);
        fprintf('[WinRelay] 已连通 WSL2 MuJoCo 首帧状态 (q1=%.3f rad, target=[%.3f, %.3f, %.3f])！\n', ...
            vals(1), vals(16), vals(17), vals(18));
    end
end

function forward_torque(msg)
    if numel(msg.data) < 6, return; end
    st = getappdata(0, 'UR5E_WIN_RELAY_STATE');
    if isempty(st) || ~isvalid(st.srv) || ~st.srv.Connected
        return;
    end
    try
        tau6 = double(msg.data(1:6));
        bytes_u8 = typecast(tau6(:), 'uint8');
        write(st.srv, bytes_u8, 'uint8');
        if ~st.first_tx_logged
            st.first_tx_logged = true;
            setappdata(0, 'UR5E_WIN_RELAY_STATE', st);
            fprintf('[WinRelay] 已向 WSL2 下发 Simulink 首帧力矩 (tau1..3=[%.2f, %.2f, %.2f] N·m)！\n', ...
                tau6(1), tau6(2), tau6(3));
        end
    catch
    end
end
