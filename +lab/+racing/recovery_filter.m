function f = recovery_filter(z,prior,pose,accept)
    % RECOVERY_FILTER   Reuse the 3.5 EKF and 3.6 gate after a bad pose reset.
    % Two scan sources, one incorrect start, identical odometry. No scoring truth.
    p = lab.racing.sim1_parameters();
    packet.t = z.t-z.t(1);
    packet.speed = p.wheelRadius*z.omegaRear(1:end-1);
    packet.gyro = z.gyroZ(1:end-1);
    packet.sigma = [.02 .02 .01];
    c = cos(prior(3));
    s = sin(prior(3));
    R = [c -s;s c];
    % Raw rear-wheel speed here (no extra encoder quantization), no calibration
    % errors injected. Position uncertainty starts at zero as in lesson 3.5.
    gate = [Inf 16.27 Inf 16.27];
    source = [1 1 2 2];
    n = size(pose,1);
    f.pose = zeros(n,3,4);
    f.accept = false(n,4);
    f.received = false(n,4);
    f.nis = nan(n,4);
    for m = 1:4
        b = source(m);
        k = find(accept(:,b) & (1:n)'>1);
        stamp = 1+4*(k-1);
        local = pose(k,:,b)-prior;
        local(:,1:2) = local(:,1:2)*R;
        packet.fix = table(stamp,stamp,local,'VariableNames',{'stamp','arrival','pose'});
        o = lab.racing.fusion_ekf(packet,"aligned",gate(m),false);
        x = o.x(1:4:end,1:3);
        x(:,1:2) = x(:,1:2)*R';
        f.pose(:,:,m) = x+prior;
        f.accept(k,m) = o.accepted;
        f.received(k,m) = o.received;
        f.nis(k,m) = o.nis;
    end
end
