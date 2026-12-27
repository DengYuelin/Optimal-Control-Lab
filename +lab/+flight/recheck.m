function a = recheck(X,U,c)
    % RECHECK   Start exactly on each historical state and replay its suffix.
    % No feedback, no GP. This tests whether the old continuation still works.
    k = size(U,2);
    e = zeros(6,k);
    peak = zeros(1,k);
    pos = zeros(1,k);
    vel = zeros(1,k);
    for i = 1:k
        x = X(:,i);
        trace = zeros(3,k-i+1);
        for j = i:k
            x = lab.flight.fly_step(x,U(:,j),c);
            if i==j, e(:,i) = x-X(:,i+1); end
            trace(:,j-i+1) = x(1:3);
        end
        [~,d] = lab.flight.project(trace);
        peak(i) = max(d);
        pos(i) = norm(x(1:3)-c.goal(1:3));
        vel(i) = norm(x(4:6)-c.goal(4:6));
    end
    a.stepDefect = vecnorm(e);
    a.peak = peak;
    a.endPosition = pos;
    a.endSpeed = vel;
    a.valid = peak<=c.radius & pos<0.025 & vel<0.05;
end
