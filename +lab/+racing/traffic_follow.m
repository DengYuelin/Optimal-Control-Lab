function [target,info] = traffic_follow(road,track,ego,queue,cap,mode)
    % TRAFFIC_FOLLOW   Fixed clearance vs. time headway and delayed braking.
    % ego = [rear x, rear y, heading, speed]. Queue entries (m/s^2) are
    % already issued, earliest first. Only the estimated lead state is used.
    arguments
        road (1,1) struct
        track (1,1) struct
        ego (1,4) double {mustBeReal,mustBeFinite}
        queue double {mustBeReal,mustBeFinite}
        cap (1,1) double {mustBeNonnegative,mustBeFinite}
        mode (1,1) string {mustBeMember(mode,["fixed","guard"])} = "guard"
    end
    assert(isempty(queue) || isvector(queue),'lab:TrafficQueue','Use one acceleration per pending tick.')
    p = road.p;
    v = max(0,ego(4));
    distance = 0;
    for a = queue(:)'
        for j = 1:round(p.Ts/p.dt)
            next = max(0,v+a*p.dt);
            distance = distance+(v+next)*p.dt/2;
            v = next;
        end
    end
    target = 0;
    info = struct('gap',NaN,'reserve',NaN,'forcedBrake',true,'closing',NaN,...
        'queuedM',distance,'queuedV',v,'stopM',v^2/(2*3.5),'gapAfter',NaN);
    if ~track.valid, return; end
    centre = ego(1:2)+p.lr*[cos(ego(3)) sin(ego(3))];
    s = lab.racing.traffic_project(road,centre);
    delay = numel(queue)*p.Ts;
    pred = lab.racing.traffic_predict(road,track,[0;p.Ts+delay],"lane");
    lead = max(0,diff(pred.s)/(p.Ts+delay));
    info.closing = ego(4)-lead;
    info.gap = mod(pred.s(1)-s+road.L/2,road.L)-road.L/2-p.length;
    info.gapAfter = info.gap+lead*delay-distance;
    % As in 2.12, test braking after executing every queued command.
    % Give no credit for future lead motion in this conservative test.
    available = info.gap-.16-2*pred.sigmaS(1)-distance;
    info.reserve = available-info.stopM;
    info.forcedBrake = mode=="guard" && info.reserve<0;
    if info.forcedBrake, return; end
    if mode=="fixed"
        request = lead+1.2*(info.gap-.30);
    else
        request = lead+1.2*(info.gapAfter-.30-.50*v);
        request = min(request,sqrt(2*3.5*max(available,0)));
    end
    target = min(cap,max(0,request));
end
