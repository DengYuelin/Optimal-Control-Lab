function r = traffic_run(scene,mode,delay,plant)
    % TRAFFIC_RUN   Causal two-car trial with measured scans and delayed throttle.
    % The leader script supplies only lidar geometry and post-run scores.
    % Ego pose and wheel angle are ideal here to isolate planning errors.
    arguments
        scene (1,1) string
        mode (1,1) string {mustBeMember(mode,["fixed","guard","commit","roll"])}
        delay (1,1) double {mustBeInteger,mustBeNonnegative,mustBeFinite} = 2
        plant = [] % Optional reset/step adapter for the WSL plant or its replay
    end
    p = lab.racing.sim1_parameters();
    q = lab.racing.tire_params(p);
    stride = round(p.Ts/p.dt);
    n = round(6/p.Ts);
    pre = 10*stride;
    [road,warm,other] = lab.racing.traffic_scene(scene,(-pre:stride*n)'*p.dt);
    track = [];
    for j = 1:stride:pre
        scan = lab.racing.traffic_scan(road,warm(j,1:3),other(j,1:3));
        track = lab.racing.traffic_track(road,warm(j,1:3),scan,track,p.Ts);
    end
    p = road.p;
    leader = other(pre+1:end,:);
    X = zeros(n*stride+1,4);
    X(1,:) = warm(pre+1,:);
    wheel = zeros(size(X,1),1);
    if ~isempty(plant)
        state = plant([0 X(1,:)]);
        X(1,:) = state(1:4);
        wheel(1) = state(5);
    end
    z = [0 0];
    memory = [];
    plan = [];
    commands = zeros(n+delay,1);
    log = nan(n,21);
    action = strings(n,1);
    cap = 2.4;
    policy = "guard";
    if mode=="fixed", policy = "fixed"; end
    for k = 1:n
        j = 1+(k-1)*stride;
        x = X(j,:);
        scan = lab.racing.traffic_scan(road,x(1:3),leader(j,1:3));
        track = lab.racing.traffic_track(road,x(1:3),scan,track,p.Ts);
        queue = commands(k:k+delay-1);
        [target,info] = lab.racing.traffic_follow(road,track,x,queue,cap,policy);
        [s,d,yaw] = lab.racing.traffic_project(road,x(1:2));
        row = lab.racing.opt_at(road.rows,s,true);
        ref = [0 yaw row(5)];
        action(k) = "follow";
        score = [NaN NaN NaN];
        merge = false;
        if mode=="commit" || mode=="roll"
            [plan,ref,score] = lab.racing.traffic_pass(road,track,x,queue,plan,mode);
            action(k) = plan.action;
            merge = plan.merge;
            if action(k)=="pass" || action(k)=="clear"
                target = cap;
                info.forcedBrake = false;
            elseif action(k)=="abort" && plan.stop
                target = 0;
                info.forcedBrake = true;
            end
        end
        % Use the same feedback and actuator limits for every decision.
        delta = atan(p.L*ref(3));
        schedule = [[0;1] repmat([delta delta road.gains],2,1)];
        epsi = atan2(sin(x(3)-ref(2)),cos(x(3)-ref(2)));
        steer = lab.racing.track_step(schedule,0,d-ref(1),epsi,wheel(j),p);
        [cmd,memory] = lab.racing.controller(0,x(4),target,p,memory);
        commands(k+delay) = max(-6,min(3,cmd(2)));
        if info.forcedBrake, commands(k+delay) = -6; end
        log(k,:) = [(k-1)*p.Ts x(4) info.gap info.reserve info.forcedBrake target ...
            commands(k+delay) commands(k) info.closing info.queuedM info.queuedV ...
            s d ref(1) steer track.valid track.age score merge];
        if isempty(plant)
            for l = j:j+stride-1
                [X(l+1,:),z] = lab.racing.dynamic_step(X(l,:),z,[wheel(l) commands(k)],p,q,"bounded");
                wheel(l+1) = lab.racing.steer_step(wheel(l),steer,p,"servo");
            end
        else
            values = plant([1 steer commands(k)]);
            X(j+(1:stride),:) = values(:,1:4);
            wheel(j+(1:stride)) = values(:,5);
        end
        ii = j+(1:stride);
        if any(lab.racing.traffic_gap(X(ii,:),leader(ii,:))<=0 | X(ii,4)<-1e-6)
            X = X(1:j+stride,:);
            wheel = wheel(1:j+stride);
            leader = leader(1:j+stride,:);
            break
        end
    end
    % Evaluate simultaneous physical footprints every 10 ms, never extending
    % a failed trial with decisions made after the first impact.
    gap = lab.racing.traffic_gap(X,leader);
    wall = lab.racing.body_gap(road.grid,X(:,1:3));
    last = find(min(gap,wall)<=0 | X(:,4)<-1e-6,1);
    if isempty(last)
        last = size(X,1);
        r.status = "finished";
    elseif min(gap(last),wall(last))<=0
        r.status = "contact";
    else
        r.status = "reverse"; % the following model only supports forward motion
    end
    r.scene = scene;
    r.mode = mode;
    r.delay = delay;
    r.t = (0:last-1)'*p.dt;
    r.X = X(1:last,:);
    r.leader = leader(1:last,:);
    r.wheel = wheel(1:last);
    r.gap = gap(1:last);
    r.wall = wall(1:last);
    idx = 1:ceil((last-1)/stride);
    r.ticks = array2table(log(idx,:),'VariableNames',{'t','v','gap','reserve',...
        'forcedBrake','target','acc','appliedAcc','closing','queuedM','queuedV','s','d',...
        'refD','steer','valid','age','passGap','exitGap','wallGap','merge'});
    r.ticks.action = action(idx);
end
