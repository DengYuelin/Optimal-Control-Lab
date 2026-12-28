function step = icp_motion(z)
    % ICP_MOTION   3.4 wheel + gyro displacement between adjacent lidar scans.
    % Each row is [dx dy dpsi] in the PREVIOUS rear-axle frame (m, m, rad).
    p = lab.racing.sim1_parameters();
    stride = round(p.Ts/p.dt);
    assert(mod(height(z)-1,stride)==0,'lab:Clock','Expected complete control intervals.')
    path = lab.racing.dead_reckoning(z);
    sampled = path.gyro(1:stride:end,:);
    change = diff(sampled);
    c = cos(sampled(1:end-1,3));
    s = sin(sampled(1:end-1,3));
    step = [c.*change(:,1)+s.*change(:,2),-s.*change(:,1)+c.*change(:,2),change(:,3)];
end
