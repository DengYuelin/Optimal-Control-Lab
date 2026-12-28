function [plan,ref,score] = traffic_pass(road,track,ego,queue,plan,mode,adaptive)
    % TRAFFIC_PASS   One left passing lane, a following option and a retreat.
    % All decisions are in the estimated map frame. No scenario or script ID.
    [s,d,yaw] = lab.racing.traffic_project(road,ego(1:2));
    if isempty(plan)
        plan.start = s;
        plan.returnAt = 7.6;
        % For a slower obstacle the final check must happen sooner, while
        % the rearward separation is still observable in the lidar FOV.
        if nargin>6 && adaptive && track.valid
            [~,lead] = lab.racing.traffic_follow(road,track,ego,queue,2.4,"guard");
            span = (lead.gap+1.05)*ego(4)/max(.1,lead.closing);
            plan.returnAt = min(7.6,max(3.8,span));
        end
        plan.action = "follow";
        plan.stop = false;
        plan.wall = NaN;
        plan.exit = true;
        plan.tried = false;
        plan.merge = mode=="commit";
    end
    u = wrap(s-plan.start,road.L);
    row = lab.racing.opt_at(road.rows,s,true);
    ref = [0 yaw row(5)];
    score = [NaN NaN plan.wall];
    if plan.action=="clear" || (plan.action=="follow" && plan.tried), return; end
    if plan.action=="abort"
        if ~plan.stop
            ref = path(road,s,u,plan.back);
        else
            ref = [plan.offset yaw row(5)];
        end
        return
    end
    if ~plan.tried
        plan.tried = true;
        if ~track.valid || track.age>0, return; end
        plan.wall = staticCheck(road,s,plan.returnAt);
    end
    if u>=plan.returnAt+2.8
        plan.action = "clear";
        return
    end
    % One sample per control tick, matched by time, not by nearest points
    % on the two paths. The candidate cruises at the trial's 2.4 m/s cap.
    t = (0:road.p.Ts:1.8)';
    distance = ego(4)*t;
    % Until the observed rearward gap supports the return, test a parallel
    % lane. The finite return must fit into the remaining checked horizon.
    back = Inf;
    if plan.merge, back = plan.returnAt; end
    if track.valid && ~plan.merge && u+distance(end)>=plan.returnAt+2.8 && track.age<=.08
        now = lab.racing.traffic_predict(road,track,0,"lane");
        ahead = wrap(s+road.p.lr-now.s,road.L);
        if ahead>road.p.length/2+now.halfS+.05, back = plan.returnAt; end
    end
    pass = path(road,s+distance,u+distance,back);
    score(3) = plan.wall;
    if track.valid
        pred = lab.racing.traffic_predict(road,track,t,"lane");
        a = lab.racing.opt_at(road.rows,s+distance,true);
        heading = pass(:,2)-a(:,4);
        c = abs(cos(heading));
        b = abs(sin(heading));
        p = road.p;
        ds = wrap(pred.s-s-distance-p.lr*cos(heading),road.L);
        dd = pred.d-pass(:,1)-p.lr*sin(heading);
        gapS = abs(ds)-pred.halfS-(p.length*c+p.width*b)/2;
        gapD = abs(dd)-pred.halfD-(p.width*c+p.length*b)/2;
        score(1) = min(max(gapS,gapD))-.05;
        % Stopping behind the latest occupied interval is a sufficient
        % retreat. Honour the pending commands before braking.
        [~,info] = lab.racing.traffic_follow(road,track,ego,queue,2.4,"guard");
        score(2) = info.reserve;
    end
    if plan.action=="follow"
        % At the planned start of the return, there must be enough relative
        % progress to be a whole car length ahead. No pass at equal speeds.
        closing = ego(4)-(pred.s(end)-pred.s(1))/t(end);
        gain = closing*plan.returnAt/max(.1,ego(4));
        if ~(plan.wall>0 && score(1)>0 && score(2)>0 && gain>info.gap+2*p.length), return; end
        plan.action = "pass";
    elseif mode=="roll" && ~plan.merge
        if ~track.valid || track.age>.08 || score(1)<=0 || (u>=plan.returnAt && isinf(back))
            % If still behind, finish the outward blend while slowing, then
            % return early. Otherwise brake in the current channel.
            plan.action = "abort";
            plan.offset = d;
            plan.back = max(u,2.8);
            plan.stop = ~(plan.exit && score(2)>0 && staticCheck(road,plan.start,plan.back)>0);
            ref = [d yaw row(5)];
            if ~plan.stop, ref = path(road,s,u,plan.back); end
            return
        end
        plan.exit = plan.exit && score(2)>0;
        plan.merge = isfinite(back);
    end
    ref = pass(1,:);
end

function clearance = staticCheck(road,start,back)
    u = (0:.04:10.4)';
    ref = path(road,start+u,u,back);
    pose = lab.racing.traffic_pose(road,start+u,ref(:,1));
    pose(:,3) = ref(:,2);
    clearance = min(lab.racing.body_gap(road.grid,pose,road.margin,.20));
    p = road.p;
    angle = atan(p.L*ref(:,3));
    if any(angle<p.steer(1) | angle>p.steer(2) | 2.4^2*abs(ref(:,3))>.76*.75*9.81) ...
            || any(abs(diff(angle))/.04*2.4>3.2)
        clearance = -Inf;
    end
end

function ref = path(road,s,u,back)
    % Quintic lateral blends have zero slope and curvature at both ends.
    [down,d1,d2] = blend(u-back);
    [up,b1,b2] = blend(u);
    d = .65*[up-down b1-d1 b2-d2];
    row = lab.racing.opt_at(road.rows,s,true);
    k = row(:,5);
    g = 1-d(:,1).*k;
    % Locally constant road curvature on this straight.
    turn = atan2(d(:,2),g);
    curvature = (k.*(g.^2+2*d(:,2).^2)+g.*d(:,3))./(g.^2+d(:,2).^2).^1.5;
    ref = [d(:,1) row(:,4)+turn curvature];
end

function [v,d,dd] = blend(x)
    z = max(0,min(1,x/2.8));
    v = z.^3.*(10-15*z+6*z.^2);
    d = 30*z.^2.*(1-z).^2/2.8;
    dd = 60*z.*(1-z).*(1-2*z)/2.8^2;
end

function d = wrap(d,L)
    d = mod(d+L/2,L)-L/2;
end
