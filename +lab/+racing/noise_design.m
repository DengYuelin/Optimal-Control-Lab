function d = noise_design(p)
    % NOISE_DESIGN   Observation contract and a steering jitter budget (lesson 2.6).
    % [xCG, yCG, yaw, vx, wheel], SI units, independent per control instant.
    d.sigma = [.020 .020 .010 .030 .005];
    d.v = 2.4;
    d.seed = [2501 2502 2503];
    d.gaussian = ["gaussian" "quiet" "budget"];
    d.cases = ["oracle" "actuator" "white" "bias" d.gaussian];
    d.budget = .5*3.2*p.Ts;
    d.target = lab.racing.tracking_design(p,d.v);
    d.base = d.target.feed;
    % Keep the same straight design speed and feedforward as the 2.5 winner.
    [A,B] = lab.racing.path_linearization(p,p.speeds(1),0);
    [Av,Bv] = lab.racing.path_linearization(p,d.v,0);
    Q = d.target.Q;
    grid = (.05:.01:.15)';
    gains = zeros(numel(grid),3);
    jitter = zeros(size(grid));
    closed = zeros(size(grid));
    for j = 1:numel(grid)
        Q(1,1) = 1/grid(j)^2;
        K = lab.control.discrete_lqr(A,B,Q,d.target.R);
        gains(j,:) = K;
        % First-order error of the rear point includes -lr*angular error.
        % Compare independently noisy measurements of the SAME straight state.
        sd = [K(1)*d.sigma(1) (K(2)-p.lr*K(1))*d.sigma(3) K(3)*d.sigma(5)];
        Veta = sd*sd';
        jitter(j) = sqrt(2*Veta);
        % Include feedback of previous noisy commands in a straight-line
        % small-signal model at TEST speed. Sigma = Acl*Sigma*Acl' + Veta*B*B'.
        Acl = Av-Bv*K;
        assert(max(abs(eig(Acl)))<1,'Steady covariance requires stable feedback.')
        W = Veta*(Bv*Bv');
        Sigma = reshape((eye(9)-kron(Acl,Acl))\W(:),3,3);
        D = K*(Acl-eye(3));
        closed(j) = sqrt(D*Sigma*D'+((1+K*Bv)^2+1)*Veta);
    end
    d.search = array2table([grid gains jitter closed],'VariableNames',...
        {'scaleM','Ky','Kpsi','Kdelta','directRad','closedRad'});
    d.choice = [find(jitter<=d.budget,1),find(closed<=d.budget,1)];
    assert(numel(d.choice)==2,'No tested gain meets the jitter budget.')
    d.schedules.gaussian = d.base;
    for j = 1:2
        name = d.gaussian(j+1);
        d.schedules.(name) = d.base;
        d.schedules.(name)(:,4:6) = repmat(gains(d.choice(j),:),size(d.base,1),1);
    end
end
