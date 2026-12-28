function run = follow_route(t,grid,speed,delay,mu,model,observe)
    % FOLLOW_ROUTE   2.5 LQR, 2.1 speed PI and 2.4 tyres on one accepted path.
    % Speed is the initial speed (m/s), delay the number of queued control ticks.
    % Collision scores use the withheld grid only after closed-loop integration.
    % Optional 3.25 sensor: pose = observe([xR yR yaw],time) in m, rad and s.
    arguments
        t (1,1) struct
        grid (1,1) struct
        speed (1,1) double {mustBeNonnegative,mustBeFinite}
        delay (1,1) double {mustBeInteger,mustBeNonnegative} = 0
        mu (1,1) double {mustBePositive,mustBeFinite} = .75
        model (1,1) string = "bounded"
        observe = []
    end
    p = t.p;
    q = lab.racing.tire_params(p);
    q.limit = q.limit*mu/q.mu;
    q.C = q.C*mu/q.mu;
    q.mu = mu;
    stride = round(p.Ts/p.dt);
    limit = ceil(min(t.until,5+2*t.s(end)/mean(t.v))/p.Ts);
    X = zeros(1+stride*limit,4);
    wheel = zeros(size(X,1),1);
    X(1,:) = [t.initial speed];
    z = [0 0];
    last = p.first;
    memory = [];
    ticks = nan(limit+1,8);
    commands = zeros(limit+delay,2);
    status = "timeout";
    for k = 1:limit+1
        j = (k-1)*stride+1;
        x = X(j,:);
        pose = x(1:3);
        if ~isempty(observe), pose = observe(pose,(k-1)*p.Ts); end
        [s,ey,~,last] = lab.racing.project(pose,p,last);
        epsi = lab.racing.heading_error(s,pose(3),p,last);
        ticks(k,1:4) = [(k-1)*p.Ts s ey epsi];
        if s>=t.s(end)-1e-8, status = "finished"; break; end
        if ticks(k,1)>=t.until, status = "expired"; break; end
        if k>limit, break; end
        u = s/t.s(2);
        i = min(numel(t.v)-1,1+floor(u));
        target = t.v(i)+(u+1-i)*(t.v(i+1)-t.v(i));
        [cmd,memory] = lab.racing.controller(ey,x(4),target,p,memory);
        cmd(1) = lab.racing.track_step(t.schedule,s,ey,epsi,wheel(j),p);
        commands(k+delay,:) = cmd;
        ticks(k,5:8) = [cmd commands(k,:)];
        for l = j:j+stride-1
            [X(l+1,:),z] = lab.racing.dynamic_step(X(l,:),z,[wheel(l) commands(k,2)],p,q,model);
            wheel(l+1) = lab.racing.steer_step(wheel(l),commands(k,1),p,"servo");
        end
    end
    % Truncate at first contact. Exclude all later observations and decisions.
    gap = lab.racing.body_gap(grid,X(1:j,1:3),0);
    contact = find(gap<=0,1);
    if ~isempty(contact)
        j = contact;
        status = "contact";
        k = 1+floor((j-1)/stride);
        if mod(j-1,stride)==0, ticks(k,5:8) = NaN; end
    end
    run.status = status;
    run.X = X(1:j,:);
    run.wheel = wheel(1:j);
    run.gap = gap(1:j);
    run.t = (0:j-1)'*p.dt;
    % Match the deployed score: only command ticks. At the clamped endpoint
    % the Euclidean projection error can include longitudinal overshoot.
    ticks = ticks(1:k,:);
    run.ticks = array2table(ticks(isfinite(ticks(:,5)),:),'VariableNames',...
        {'t','s','ey','epsi','steer','acc','appliedSteer','appliedAcc'});
    run.rmsCm = 100*sqrt(mean(run.ticks.ey.^2));
    run.peakCm = 100*max(abs(run.ticks.ey));
    run.sat = sum(run.ticks.steer>=p.steer(2)-1e-8 | run.ticks.steer<=p.steer(1)+1e-8);
    run.rate = sum(abs(diff(run.wheel))>=3.2*p.dt-1e-9);
end
