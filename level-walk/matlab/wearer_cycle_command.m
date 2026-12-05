function msg = wearer_cycle_command(cycle, id)
%WEARER_CYCLE_COMMAND 将“周期百分比 + 六个绝对关节角(度)”转换为 ROS 2 轨迹。
% 六列依次为右髋、膝、踝和左髋、膝、踝。空表表示恢复内置步态。
    arguments
        cycle double
        id (1,1) string
    end
    assert(~isempty(regexp(char(id),'^[A-Za-z0-9_-]{1,64}$','once')), ...
        'LLE:CommandID','命令标识格式错误。');
    msg = ros2message('trajectory_msgs/JointTrajectory');
    msg.header.frame_id = char(id);
    point = ros2message('trajectory_msgs/JointTrajectoryPoint');
    msg.joint_names = cell(0,1);
    msg.points = repmat(point,0,1);
    if isempty(cycle), return; end
    assert(size(cycle,2)==7 && size(cycle,1)>=3 && size(cycle,1)<=257 && all(isfinite(cycle),'all'), ...
        'LLE:CycleTable','请在六个关节列填写有限数值，单位为度。');
    phase = cycle(:,1);
    assert(phase(1)==0 && phase(end)==100 && all(diff(phase)>0), ...
        'LLE:CyclePhase','相位须从 0%% 递增至 100%%。');
    q = deg2rad(cycle(:,2:end));
    assert(max(abs(q(end,:)-q(1,:)))<=1e-6,'LLE:CycleClosure','一个周期首行、末行的六个角度须相同。');
    assert(all(abs(q)<=[2.5 2.5 1 2.5 2.5 1],'all'), ...
        'LLE:JointLimits','超出模型机械角度范围。髋膝限值为 ±143.24°，踝为 ±57.29°。');
    t = phase*1.60/100;
    assert(all(abs(diff(q)./diff(t))<=8+1e-9,'all'), ...
        'LLE:RateLimits','相邻行变化过快。请减小角度差，使各关节速度不超过 8 rad/s。');
    msg.joint_names = {'j_hip_r';'j_knee_r';'j_foot_r';'j_hip_l';'j_knee_l';'j_foot_l'};
    point.velocities = zeros(0,1);
    point.accelerations = zeros(0,1);
    point.effort = zeros(0,1);
    msg.points = repmat(point,numel(t),1);
    for i = 1:numel(t)
        ns = round(t(i)*1e9);
        msg.points(i).time_from_start.sec = int32(floor(ns/1e9));
        msg.points(i).time_from_start.nanosec = uint32(mod(ns,1e9));
        msg.points(i).positions = q(i,:).';
    end
end
