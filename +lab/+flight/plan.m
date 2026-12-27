function best = plan(x,t,c)
    % PLAN   Search a finite family of bridges. All start at the measured state.
    % The controller never queries the physical wind. It can use an estimated
    % acceleration residual and/or historical terminal states if provided.
    h = c.dt;
    [s,~] = lab.flight.project(x(1:3));
    [~,d] = lab.flight.path(s);
    rate = max(0,d'*x(4:6)/(d'*d));
    H = c.H;
    if isempty(c.history)
        % Jointly choose a future point and its tangent speed. The cubic
        % progress between endpoints also specifies the virtual reference.
        [ds,nu] = ndgrid(0.005:0.005:0.46,0:0.04:0.48);
        valid = s+ds < 1;
        finish = s+ds(valid)';
        speed = nu(valid)';
        [p,dp] = lab.flight.path(finish);
        targets = [p;dp.*speed];
        index = zeros(size(finish));
        value = zeros(size(finish));
    else
        % Require the predicted terminal position AND velocity to be a
        % recorded sample. The learned value can be switched independently.
        m = c.history;
        index = find(m.s > s+1e-5 & m.s<1-1e-5);
        finish = m.s(index);
        targets = m.X(:,index);
        [~,dp] = lab.flight.path(finish);
        speed = max(0,sum(dp.*targets(4:6,:),1)./sum(dp.^2,1));
        value = m.V(index);
    end
    % The last few samples may terminate early at the hover state.
    if 1-s < 0.45
        remaining = 2:H;
    else
        remaining = H;
    end
    ng = numel(remaining);
    n = [H*ones(size(finish)),remaining];
    finish = [finish ones(1,ng)];
    speed = [speed zeros(1,ng)];
    targets = [targets repmat(c.goal,1,ng)];
    index = [index zeros(1,ng)];
    value = [value zeros(1,ng)];

    % Minimum squared net acceleration with both endpoints fixed. The
    % acceleration is affine in time, with zero-mean slope basis b.
    T = n*h;
    meanA = (targets(4:6,:)-x(4:6))./T;
    offset = targets(1:3,:)-x(1:3)-0.5*(x(4:6)+targets(4:6,:)).*T;
    slope = 12*offset./(h^2*n.*(n.^2-1));
    % Filter clearly unreachable endpoints before simulating all samples.
    peak = max(vecnorm(meanA+0.5*slope.*(n-1)),vecnorm(meanA-0.5*slope.*(n-1)));
    use = find(peak < c.maxInput+6);
    if isempty(use), [~,use] = min(peak); end
    n = n(use);
    T = T(use);
    finish = finish(use);
    speed = speed(use);
    index = index(use);
    value = value(use);
    meanA = meanA(:,use);
    slope = slope(:,use);
    p = repmat(x(1:3),1,numel(use));
    v = repmat(x(4:6),1,numel(use));
    cost = zeros(size(n));
    violation = zeros(size(n));
    furthest = zeros(size(n));
    predicted = zeros(3,numel(use),H);
    weights = c.weight;
    previous = s;
    backwards = zeros(size(n));
    % At tick k, step i uses u_(k+i-1|k) and scores the position at k+i.
    for i = 1:H
        live = (i<=n);
        a = (meanA+slope.*((n+1)/2-i)).*live;
        u = a+c.drag*v.*abs(v)-lab.flight.estimate(p(1,:),c.gp);
        if i==1, first = u; end
        violation = max(violation,(vecnorm(u)-c.maxInput).*live);
        p = p+h*v+0.5*h^2*a;
        v = v+h*a;
        predicted(:,:,i) = p;
        b = min(1,i./n);
        progress = s+(finish-s).*(3*b.^2-2*b.^3)+T.*b.*(1-b).*((1-b)*rate-b.*speed);
        backwards = max(backwards,previous-progress);
        previous = progress;
        [r,tangent] = lab.flight.path(progress);
        lag = sum(tangent.*(p-r),1)./vecnorm(tangent);
        contour2 = max(0,sum((p-r).^2,1)-lag.^2);
        furthest = max(furthest,vecnorm(p-r));
        stage = weights(1)*contour2+weights(2)*lag.^2+weights(3)*sum(u.^2,1);
        if c.mode=="clock"
            target = lab.flight.path(lab.flight.schedule(t+i*h,c.clock));
            stage = stage+60*sum((p-target).^2,1);
        end
        cost = cost+h*live.*(1+stage);
    end
    switch c.mode
        case "progress"
            cost = cost-c.advance*(finish-s);
        case "memory"
            cost = cost+value;
        case "clock"
            % No progress reward. Penalize arriving at hover too early.
            cost = cost+max(0,H-n)*h;
        otherwise
            error('lab:FlightMode','Unknown objective.')
    end
    residual = max(0,furthest-c.radius);
    ok = violation<=1e-8 & residual<=1e-8 & backwards<=1e-7;
    % If the finite candidate set runs out, report it. The applied command
    % is still bounded and the true rollout is scored independently.
    if any(ok)
        cost(~ok) = Inf;
    else
        cost = cost+1e3*(violation.^2+residual.^2+backwards.^2);
    end
    [score,j] = min(cost);
    raw = first(:,j);
    best.u = raw/max(1,norm(raw)/c.maxInput);
    best.target = targets(:,use(j));
    best.predicted = reshape(predicted(:,j,1:n(j)),3,[]);
    best.final = [p(:,j);v(:,j)];
    best.score = score;
    best.feasible = ok(j);
    best.future = finish(j);
    best.source = index(j);  % One-based history column; 0 means no history target.
    best.steps = n(j);
    best.value = value(j);
    best.count = nnz(ok);
end
