function run = rollout(p,vRef)
%ROLLOUT  Closed loop. Sample the controller at Ts and the plant at dt.
    validateattributes(vRef,{'double'},{'scalar','positive','finite','real'})
    stride = round(p.Ts/p.dt);
    assert(stride>=1 && abs(stride*p.dt-p.Ts)<1e-10,'Ts must be a multiple of dt.')
    n = ceil(40/p.dt)+1;
    X = zeros(n,4);
    X(1,:) = p.x0;
    U = zeros(n-1,2);
    err = zeros(n,3);             % s, lateral error, heading error
    segment = p.first;
    memory = [];
    status = "timeout";
    for k = 1:n
        x = X(k,:);
        [s,ey,epsi,segment] = lab.racing.project(x,p,segment);
        err(k,:) = [s ey epsi];
        if lab.racing.hitWall(x,p)
            status = "contact";
            break
        elseif s>=p.grid(end)
            status = "finished";
            break
        elseif k==n
            break
        end
        if mod(k-1,stride)==0
            [cmd,memory] = lab.racing.controller(ey,x(4),vRef,p,memory);
        end
        U(k,:) = cmd;
        X(k+1,:) = lab.racing.bicycle(x,cmd,p);
    end
    run.status = status;
    run.vRef = vRef;
    run.t = (0:k-1)'*p.dt;
    run.X = X(1:k,:);
    run.U = U(1:k-1,:);
    run.actual = [run.U(:,1); 0];   % ideal steering, last sample held
    if k>1, run.actual(k) = run.U(end,1); end
    run.s = err(1:k,1);
    run.ey = err(1:k,2);
    run.epsi = err(1:k,3);
    run.sample = (1:stride:k-1)';
    run.cg = run.X(:,1:2)+p.lr*[cos(run.X(:,3)) sin(run.X(:,3))];
    % Score by distance, never extrapolate after a crash or stall.
    [s,first] = unique(run.s,'stable');
    run.grid = p.grid(p.grid<=max(s));
    run.errors = zeros(0,1);
    run.speed = zeros(0,1);
    if ~isempty(run.grid)
        assert(all(diff(s)>0),'Non-monotone progress in the scoring run.')
        run.errors = interp1(s,run.ey(first),run.grid);
        run.speed = interp1(s,run.X(first,4),run.grid);
    end
    % Held input: the reversal occurs on a controller tick, not between ticks.
    change = find(run.s(2:end-1)>33 & run.s(2:end-1)<37 & ...
        run.U(1:end-1,1)>0 & run.U(2:end,1)<=0);
    run.reversals = run.s(change+1);

    % Replay file for the C++ port. Only the first five columns are observations.
    i = run.sample;
    run.samples = array2table([run.t(i),run.cg(i,:),run.X(i,3:4),run.s(i),...
        run.ey(i),run.epsi(i),run.U(i,:)],'VariableNames',...
        {'t_s','xCG_m','yCG_m','yaw_rad','vx_mps','s_m','ey_m',...
         'epsi_rad','delta_rad','a_mps2'});
end
