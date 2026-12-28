function [cmd,m,log] = mission_step(road,m,pose,v,wheel,scan,good)
    % MISSION_STEP   Driver receives only estimated state and current returns.
    % Lift the cruise cap after one estimated lap. The scenario and the
    % judge's finish gate are intentionally absent from this interface.
    [s,d,yaw] = lab.racing.traffic_project(road,pose(1:2));
    p = road.p;
    if isempty(m)
        m = struct('progress',0,'last',s,'memory',[],'track',[],...
            'plan',[],'queue',[0;0],'miss',0,'hits',0,'caution',false);
    end
    m.progress = m.progress+mod(s-m.last+road.L/2,road.L)-road.L/2;
    m.last = s;
    row = lab.racing.opt_at(road.rows,s,true);
    target = min(2.4,row(10));
    if m.progress<road.L, target = min(1.8,target); end
    ref = [0 yaw row(5)];
    action = "race";
    if m.progress<road.L, action = "base"; end
    if good
        m.hits = m.hits+1;
        m.miss = 0;
    else
        m.hits = 0;
        m.miss = m.miss+1;
    end
    if m.miss>=2, m.caution = true; end
    if m.hits>=3, m.caution = false; end
    x = [pose v];
    m.track = lab.racing.traffic_track(road,pose,scan,m.track,p.Ts);
    track = m.track;
    gap = NaN;
    brake = false;
    consider = false;
    score = [NaN NaN NaN];
    returnAt = NaN;
    merge = false;
    if track.valid
        [lead,side] = lab.racing.traffic_project(road,track.x(1:2)');
        gap = mod(lead-s-p.lr+road.L/2,road.L)-road.L/2-p.length;
        % Keep off-line walls and returns behind the ego out of the trigger.
        if isempty(m.plan) && gap>-p.length && gap<2.48 && abs(side)<.26 && track.age==0
            if gap<=.10
                target = 0;
                brake = true;
                action = "brake";
            else
                consider = true;
            end
        end
    end
    if consider || ~isempty(m.plan)
        [m.plan,ref,score] = lab.racing.traffic_pass(road,track,x,m.queue,m.plan,"roll",true);
        returnAt = m.plan.returnAt;
        merge = m.plan.merge;
        action = m.plan.action;
        if action=="follow" || action=="abort"
            [target,info] = lab.racing.traffic_follow(road,track,x,m.queue,target,"guard");
            brake = info.forcedBrake || m.plan.stop;
        elseif action=="clear"
            m.plan = [];
        end
    end
    if m.caution
        target = min(target,.9);
        action = "recover";
        brake = brake || m.miss>=12;
    end
    delta = atan(p.L*ref(3));
    schedule = [[0;1] repmat([delta delta road.gains],2,1)];
    epsi = atan2(sin(pose(3)-ref(2)),cos(pose(3)-ref(2)));
    steer = lab.racing.track_step(schedule,0,d-ref(1),epsi,wheel,p);
    [u,m.memory] = lab.racing.controller(0,v,target,p,m.memory);
    acc = max(-6,min(3,u(2)));
    if brake, acc = -6; end
    cmd = [steer m.queue(1)];
    m.queue = [m.queue(2);acc];
    log = struct('s',s,'d',d,'progress',m.progress,'refD',ref(1),'target',target,...
        'gap',gap,'valid',track.valid,'acc',acc,'action',action,...
        'passGap',score(1),'exitGap',score(2),'returnAt',returnAt,'merge',merge);
end
