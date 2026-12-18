function ros2_mujoco_tcp_sfun(block)
% ROS2_MUJOCO_TCP_SFUN  Simulink Level-2 MATLAB S-Function (100 Hz 双向 TCP <-> WSL2 ROS2 桥接模块)
% 输入端口：
%   In1 : tau_cmd    (6x1 double) 关节力矩指令 (N·m)，在 Update 阶段下发至 WSL2 /ur5e/torque_cmd
% 输出端口：
%   Out1: q          (6x1 double) 关节角 (rad)
%   Out2: dq         (6x1 double) 关节角速度 (rad/s)
%   Out3: f_ext      (3x1 double) 末端外部推力 (N)
%   Out4: target_pos (3x1 double) 外部目标位置 (m)

    setup(block);
end

function setup(block)
    block.NumInputPorts  = 1;
    block.NumOutputPorts = 4;

    block.SetPreCompInpPortInfoToDynamic;
    block.SetPreCompOutPortInfoToDynamic;

    % 输入：6 维关节力矩（设为非直通，彻底避免代数环）
    block.InputPort(1).Dimensions        = 6;
    block.InputPort(1).DatatypeID        = 0; % double
    block.InputPort(1).Complexity        = 'Real';
    block.InputPort(1).DirectFeedthrough = false;
    block.InputPort(1).SamplingMode      = 'Sample';

    % 输出：q(6), dq(6), f_ext(3), target_pos(3)
    out_dims = [6, 6, 3, 3];
    for i = 1:4
        block.OutputPort(i).Dimensions   = out_dims(i);
        block.OutputPort(i).DatatypeID   = 0; % double
        block.OutputPort(i).Complexity   = 'Real';
        block.OutputPort(i).SamplingMode = 'Sample';
    end

    block.SampleTimes = [0.01 0]; % 100 Hz 离散采样
    block.SimStateCompliance = 'DefaultSimState';

    block.RegBlockMethod('Start',     @Start);
    block.RegBlockMethod('Outputs',   @Outputs);
    block.RegBlockMethod('Update',    @Update);
    block.RegBlockMethod('Terminate', @Terminate);
end

function Start(~)
    % 先清理可能残留的旧连接
    cleanup_bridge();

    st.srv = tcpserver('127.0.0.1', 55100, 'Timeout', 0.05);
    st.q      = [-pi/2; -pi/2; pi/2; -pi/2; -pi/2; 0];
    st.dq     = zeros(6, 1);
    st.f_ext  = zeros(3, 1);
    st.target = [-0.134; 0.492; 0.488];
    st.rx_logged = false;
    st.tx_logged = false;
    setappdata(0, 'UR5E_SLX_TCP_BRIDGE', st);
    fprintf('[SimulinkBridge] TCP<->ROS2 实时桥接已启动 (127.0.0.1:55100)，等待 WSL2 MuJoCo 连入...\n');
end

function Outputs(block)
    st = getappdata(0, 'UR5E_SLX_TCP_BRIDGE');
    if ~isempty(st) && isvalid(st.srv) && st.srv.Connected
        avail = st.srv.NumBytesAvailable;
        if avail >= 144
            n_frames = floor(avail / 144);
            try
                raw_all = read(st.srv, n_frames * 144, 'uint8');
                vals = typecast(uint8(raw_all(end-143:end)), 'double');
                st.q      = double(vals(1:6)).';
                st.dq     = double(vals(7:12)).';
                st.f_ext  = double(vals(13:15)).';
                st.target = double(vals(16:18)).';
                if ~st.rx_logged
                    st.rx_logged = true;
                    fprintf('[SimulinkBridge] 已实时连通 WSL2 MuJoCo！(q1=%.3f rad, target=[%.3f, %.3f, %.3f])\n', ...
                        st.q(1), st.target(1), st.target(2), st.target(3));
                end
                setappdata(0, 'UR5E_SLX_TCP_BRIDGE', st);
            catch
            end
        end
    end

    block.OutputPort(1).Data = st.q(:);
    block.OutputPort(2).Data = st.dq(:);
    block.OutputPort(3).Data = st.f_ext(:);
    block.OutputPort(4).Data = st.target(:);
end

function Update(block)
    st = getappdata(0, 'UR5E_SLX_TCP_BRIDGE');
    if isempty(st) || ~isvalid(st.srv) || ~st.srv.Connected
        return;
    end
    try
        tau6 = double(block.InputPort(1).Data(1:6));
        write(st.srv, typecast(tau6(:), 'uint8'), 'uint8');
        if ~st.tx_logged
            st.tx_logged = true;
            setappdata(0, 'UR5E_SLX_TCP_BRIDGE', st);
            fprintf('[SimulinkBridge] 已向 WSL2 下发首帧实时力矩: tau1..3=[%.2f, %.2f, %.2f] N·m\n', ...
                tau6(1), tau6(2), tau6(3));
        end
    catch
    end
end

function Terminate(~)
    cleanup_bridge();
    fprintf('[SimulinkBridge] 仿真结束，TCP 端口 55100 已释放。\n');
end

function cleanup_bridge()
    if isappdata(0, 'UR5E_SLX_TCP_BRIDGE')
        st = getappdata(0, 'UR5E_SLX_TCP_BRIDGE');
        try
            if isfield(st, 'srv') && isvalid(st.srv)
                delete(st.srv);
            end
        catch
        end
        rmappdata(0, 'UR5E_SLX_TCP_BRIDGE');
    end
end
