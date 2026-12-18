function stop_win_relay()
% STOP_WIN_RELAY  停止后台 TCP <-> ROS 2 透传桥并释放端口
    if isappdata(0, 'UR5E_WIN_RELAY_TIMER')
        tmr = getappdata(0, 'UR5E_WIN_RELAY_TIMER');
        try
            if isvalid(tmr)
                stop(tmr);
                delete(tmr);
            end
        catch
        end
        rmappdata(0, 'UR5E_WIN_RELAY_TIMER');
    end
    old = timerfindall('Name', 'UR5e_Win_ROS2_Relay_Timer');
    if ~isempty(old)
        try stop(old); delete(old); catch, end
    end
    if isappdata(0, 'UR5E_WIN_RELAY_STATE')
        st = getappdata(0, 'UR5E_WIN_RELAY_STATE');
        try if isfield(st, 'srv') && isvalid(st.srv), delete(st.srv); end, catch, end
        rmappdata(0, 'UR5E_WIN_RELAY_STATE');
    end
end
