function r = mission_run(source)
    % MISSION_RUN   Cold launch, loop verification and continued INI driving.
    % The judge applies overlays and records finishes. Neither truth nor a
    % scenario identifier is passed to the estimator or the driver.
    arguments
        source (1,1) string {mustBeMember(source,["bundled","local","live","sparse"])} = "bundled"
    end
    io = lab.racing.mission_link(source);
    p = lab.racing.sim1_parameters();
    H = 7500;  % maximum number of command intervals
    raw = nan(1+4*H,4);
    judge = nan(1+4*H,5);
    other = nan(1+4*H,3);
    laser = nan(1801,216);
    scan.angle = -2.35+(0:5:1075)'*4.7/1079;
    front = (415:664)';
    [beams,order] = sort([(0:5:1075)';front(mod(front,5)~=0)]);
    wide.angle = -2.35+beams*4.7/1079;
    base = find(mod(beams,5)==0);
    if source=="sparse"
        wide.angle = scan.angle;
        order = 1:216;
        base = order;
    end
    log = nan(H,21);
    action = strings(H,1);
    wheel = 0;
    cmd = [0 0];
    odom = [0 0 0];
    pose = odom;
    road = [];
    driver = [];
    gate = 1;
    returnTimes = [];
    start = Inf;
    status = "timeout";
    missing = false(H,1);
    [raw(1,:),judge(1,:),rho] = io.tick([0 0 0]);
    for k = 1:H
        j = 4*k-3;
        time = (k-1)*p.Ts;
        v = raw(j,1)*p.wheelRadius;
        scan.range = rho(1:216);
        if isempty(road)
            laser(k,:) = scan.range;
            % Low-cost odometry only schedules a check. A positive decision
            % needs ICP, a consistent streak and the directed crossing.
            if time>=10 && mod(k-1,25)==0 && norm(odom(1:2))<1.8 && cos(odom(3))>.75
                z = array2table([(0:j-1)'*p.dt raw(1:j,:) [repelem(log(1:k-1,3),4);NaN]],...
                    'VariableNames',{'t','omegaRear','gyroZ','ax','ay','deltaApplied'});
                prefix = struct('t',z.t(1:4:end),'angle',scan.angle,'range',laser(1:k,:));
                [road,g] = lab.racing.mission_map(z,prefix);
                returnTimes(end+1,:) = [time g.verified]; %#ok<AGROW>
                if ~isempty(road)
                    pose = road.pose;
                    r.graph = g;
                    r.switchS = time;
                    r.prefix = prefix;
                    r.z = z;
                end
            end
        end
        if isempty(road)
            out = lab.racing.explore_step(scan.range',v,cmd(1));
            cmd = out(1:2);
            action(k) = "explore";
            log(k,1:5) = [time v cmd out(6)];
        else
            % Simulation boundary: modify the real wall returns before the
            % driver sees them. The physical INI instance is never reset.
            lap = numel(gate);
            wide.range = rho(order);
            if isinf(start) && ismember(lap,[4 5]) && judge(j,1)>-15.5 && ...
                    judge(j,1)<-15 && abs(judge(j,2))<.9 && cos(judge(j,3))>.9
                start = time;
            end
            if isfinite(start)
                s = -11+double(lap==5)*.9*(time-start+(0:4)'*p.dt);
                other(j:j+4,:) = lab.racing.traffic_pose(road,s);
                wide = lab.racing.traffic_scan(road,judge(j,1:3),other(j,:),wide);
            end
            if lap==6 && time-(gate(end)-1)*p.dt>=8 && time-(gate(end)-1)*p.dt<8.32
                wide.range(:) = NaN;
                missing(k) = true;
            end
            scan.range = wide.range(base);
            [pose,fit,ok] = lab.racing.mission_localize(road,pose,scan);
            [cmd,driver,a] = lab.racing.mission_step(road,driver,pose,v,wheel,wide,ok);
            action(k) = a.action;
            log(k,:) = [time v cmd a.target pose a.s a.d a.refD a.progress fit ok ...
                a.gap a.valid a.acc a.passGap a.exitGap a.returnAt a.merge];
        end
        ii = j+(1:4);
        [raw(ii,:),judge(ii,:),rho] = io.tick([~isempty(road) cmd]);
        for l = j:j+3
            h = raw(l,2)*p.dt;
            d = raw(l,1)*p.wheelRadius*p.dt;
            wheel = lab.racing.steer_step(wheel,cmd(1),p,"servo");
            if isempty(road)
                odom = advance(odom,h,d);
            else
                pose = advance(pose,h,d);
            end
        end
        % Physical stop and finish gates are independent of estimated station.
        gap = lab.racing.traffic_gap(judge(ii,:),other(ii,:));
        hit = find(judge(ii,5)>0 | gap<=0 | judge(ii,4)<-1e-6,1);
        last = j+4;
        if ~isempty(hit)
            last = j+hit;
            status = "contact";
            if judge(last,4)<-1e-6, status = "reverse"; end
            break
        end
        if isempty(road) && time>=70
            status = "unverified";
            break
        end
        if j-gate(end)>2000
            crossing = find(judge(ii-1,1)<0 & judge(ii,1)>=0 & abs(judge(ii,2))<1.2 & ...
                cos(judge(ii,3))>.8,1);
            if ~isempty(crossing)
                gate(end+1) = j+crossing; %#ok<AGROW>
                % Do not carry the old lap's actor into a partial tick
                % after crossing the gate between two observations.
                other(gate(end)+1:last,:) = NaN;
                start = Inf;
                if source=="live", fprintf('Gate %d at %.2f s\n',numel(gate)-1,(gate(end)-1)*p.dt); end
                if numel(gate)==7
                    last = gate(end);
                    status = "finished";
                    break
                end
            end
        end
    end
    r.replayMax = io.finish();
    r.status = status;
    r.road = road;
    r.checks = returnTimes;
    r.gate = gate;
    r.t = (0:last-1)'*p.dt;
    r.truth = judge(1:last,:);
    r.other = other(1:last,:);
    r.ticks = array2table(log(1:k,:),'VariableNames',{'t','v','steer','appliedAcc','target',...
        'xHat','yHat','yawHat','s','d','refD','progress','fitM','accepted','gap','valid','acc',...
        'passGap','exitGap','returnAt','merge'});
    r.ticks.action = action(1:k);
    r.ticks.missing = missing(1:k);
end

function q = advance(q,h,d)
    yaw = q(3)+h/2;
    q = q+[d*cos(yaw) d*sin(yaw) h];
end
