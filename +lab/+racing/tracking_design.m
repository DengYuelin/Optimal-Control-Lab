function d = tracking_design(p,v)
    % TRACKING_DESIGN   Offline gain tables for one nominal forward speed.
    % Each row: s, reference wheel angle, feedforward command, Ky, Kpsi, Kdelta.
    % Modes add one change at a time, with common cost and a fixed control clock.
    d.modes = ["fixed" "feed" "speed" "tv"];
    d.v = v;
    d.Q = diag(1./[.05 .15 .25].^2);
    d.R = 1/.30^2;
    [A0,B0] = lab.racing.path_linearization(p,p.speeds(1),0);
    [A,B] = lab.racing.path_linearization(p,v,0);
    d.K0 = lab.control.discrete_lqr(A0,B0,d.Q,d.R);
    [d.K,d.P] = lab.control.discrete_lqr(A,B,d.Q,d.R);

    % The original polyline is still used for position and heading errors.
    % Estimate curvature at its vertices and average over about half a metre.
    psi = unwrap(atan2(p.tan(:,2),p.tan(:,1)));
    curvature = movmean(2*diff(psi)./(p.ds(1:end-1)+p.ds(2:end)),5);
    ds = v*p.Ts;
    n = ceil((p.grid(end)-p.s0)/ds)+1;
    s = p.s0+(0:n)'*ds;
    kappa = interp1(p.s(2:end-1),curvature,s);
    delta = atan(p.L*kappa);
    % Invert one interval of the linear servo for the reference sequence.
    % An actual rate or angle limit can break this nominal relationship.
    ff = delta(1:n)+diff(delta)/B(3);

    % One backward Riccati pass along the entire nominal run, terminal
    % value equal to the straight continuation at this speed.
    Ak = zeros(3,3,n);
    Bk = zeros(3,1,n);
    for i = 1:n
        [Ak(:,:,i),Bk(:,:,i)] = lab.racing.path_linearization(p,v,kappa(i));
    end
    K = lab.control.finite_lqr(Ak,Bk,d.Q,d.R,d.P,n);
    s = s(1:n);
    ref = [s delta(1:n) ff];
    d.kappa = kappa(1:n);
    d.fixed = [s zeros(n,2) repmat(d.K0,n,1)];
    d.feed = [ref repmat(d.K0,n,1)];
    d.speed = [ref repmat(d.K,n,1)];
    d.tv = [ref reshape(K,3,n)'];
end
