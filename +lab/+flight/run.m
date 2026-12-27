function a = run(c)
    % RUN   Apply the first command only, then measure the new state.
    X = zeros(6,c.maxSteps+1);
    U = zeros(3,c.maxSteps);
    X(:,1) = c.start;
    plans = cell(1,c.maxSteps);
    reached = false;
    for k = 1:c.maxSteps
        q = lab.flight.plan(X(:,k),(k-1)*c.dt,c);
        plans{k} = q;
        U(:,k) = q.u;
        X(:,k+1) = lab.flight.fly_step(X(:,k),q.u,c);
        e = X(:,k+1)-c.goal;
        reached = norm(e(1:3))<0.025 && norm(e(4:6))<0.05;
        if reached, break; end
    end
    a.X = X(:,1:k+1);
    a.U = U(:,1:k);
    a.plans = [plans{1:k}];
    a.t = (0:k)*c.dt;
    [a.s,a.distance] = lab.flight.project(a.X(1:3,:));
    a.reached = reached;
    a.valid = reached && max(a.distance)<=c.radius && max(vecnorm(a.U))<=c.maxInput+1e-8;
    a.peak = max(a.distance);
    a.effort = c.dt*sum(a.U.^2,'all');
    a.empty = nnz(~[a.plans.feasible]);
    a.duration = a.t(end);
    a.mode = c.mode;
end
