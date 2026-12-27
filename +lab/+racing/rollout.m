function run = rollout(p,vRef,timing,model,schedule)
    % ROLLOUT   Closed loop. Two arguments preserve the lesson 2.1 ideal plant.
    if nargin<5, schedule = []; end
    if nargin<4, model = "kinematic"; end
    assert(ismember(model,["kinematic","linear","bounded"]),'Unknown model')
    if nargin<3
        timing = struct('periodMs',p.Ts*1000,'delayMs',0,'mode',"ideal",'missAt',inf);
    end
    p.Ts = timing.periodMs/1000;
    lag = round(timing.delayMs/1000/p.dt);
    assert(lag>=0 && abs(lag*p.dt-timing.delayMs/1000)<1e-10,'Delay must align with dt.')
    assert(ismember(timing.mode,["ideal","tick","rate","lag","servo"]),'Unknown steering mode.')
    validateattributes(vRef,{'double'},{'scalar','positive','finite','real'})
    stride = round(p.Ts/p.dt);
    assert(stride>=1 && abs(stride*p.dt-p.Ts)<1e-10,'Ts must be a multiple of dt.')
    n = ceil(40/p.dt)+1;
    X = zeros(n,4);
    X(1,:) = p.x0;
    q = lab.racing.tire_params(p);
    lateral = [0 0];
    U = zeros(n-1,2);              % newly computed command, held for logging
    sent = zeros(n-1,2);           % accepted by the output stage
    applied = zeros(n-1,2);        % after the transport queue
    actual = zeros(n,1);           % physical steering at the start of each step
    held = [0 0];
    missed = [];
    err = zeros(n,3);             % s, lateral error, heading error
    segment = p.first;
    memory = [];
    status = "timeout";
    % j indexes physical states, starting at 1. Sample k reads row
    % j = 1+(k-1)*stride. U stores held requests, actual stores wheel angles.
    for j = 1:n
        x = X(j,:);
        [s,ey,epsi,segment] = lab.racing.project(x,p,segment);
        if ~isempty(schedule), epsi = lab.racing.heading_error(s,x(3),p,segment); end
        err(j,:) = [s ey epsi];
        if lab.racing.hitWall(x,p)
            status = "contact";
            break
        elseif s>=p.grid(end)
            status = "finished";
            break
        elseif j==n
            break
        end
        if mod(j-1,stride)==0
            [cmd,memory] = lab.racing.controller(ey,x(4),vRef,p,memory);
            if ~isempty(schedule)
                % Keep the 2.1 speed PI and replace only steering.
                cmd(1) = lab.racing.track_step(schedule,s,ey,epsi,actual(j),p);
            end
            if isempty(missed) && s>=timing.missAt
                missed = j;        % computation finished late, keep the old output
            else
                held = cmd;
            end
        end
        U(j,:) = cmd;
        sent(j,:) = held;
        if j>lag, applied(j,:) = sent(j-lag,:); end
        if timing.mode=="ideal"
            actual(j) = applied(j,1);
            actual(j+1) = actual(j);
        else
            actual(j+1) = lab.racing.steer_step(actual(j),applied(j,1),p,timing.mode);
        end
        u = [actual(j) applied(j,2)];
        if model=="kinematic"
            X(j+1,:) = lab.racing.bicycle(x,u,p);
        else
            [X(j+1,:),lateral] = lab.racing.dynamic_step(x,lateral,u,p,q,model);
        end
    end
    run.status = status;
    run.vRef = vRef;
    run.t = (0:j-1)'*p.dt;
    run.X = X(1:j,:);
    run.U = U(1:j-1,:);
    run.sent = sent(1:j-1,:);
    run.applied = applied(1:j-1,:);
    run.actual = actual(1:j);
    run.missed = missed;
    run.timing = timing;
    run.s = err(1:j,1);
    run.ey = err(1:j,2);
    run.epsi = err(1:j,3);
    run.sample = (1:stride:j-1)';
    run.cg = run.X(:,1:2)+p.lr*[cos(run.X(:,3)) sin(run.X(:,3))];
    % A large oscillation can revisit a station. Use its first forward crossing.
    run.grid = p.grid(p.grid<=max(run.s));
    [run.errors,run.speed] = lab.racing.passages(run,run.grid);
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
