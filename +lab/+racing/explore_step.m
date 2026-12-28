function [cmd,info] = explore_step(rho,v,previous,cruise,policy)
    % EXPLORE_STEP   MATLAB counterpart of the map-free C++ driver in 3.11.
    % cmd = [steer acc wanted sight cap referenceSpeed], no absolute pose.
    arguments
        rho (216,1) double {mustBeReal,mustBeFinite,mustBePositive}
        v (1,1) double {mustBeReal,mustBeFinite}
        previous (1,1) double {mustBeReal,mustBeFinite}
        cruise (1,1) double {mustBeReal,mustBeFinite,mustBePositive} = 2.6
        policy (1,1) string {mustBeMember(policy,["center","fixed","explore","noBearing"])} = "explore"
    end
    p = lab.racing.sim1_parameters();
    step = 4.7*5/1079;
    angle = -2.35+(0:215)'*step;
    weight = min(rho,5).^3.*(abs(angle)<1.55);
    bearing = min(.4,max(-.4,.30*atan2(weight'*sin(angle),weight'*cos(angle))));
    arm = p.lr+p.lidarX;
    hits = lab.racing.scan_points(zeros(216,3),angle,rho,[arm 0 0]);
    steer = (-20:20)*.02;
    if policy=="center", steer = bearing; end
    d = .1*(1:36)';
    kappa = tan(steer)/p.L;
    yaw = d*kappa;
    % Write straight motion explicitly to avoid division by zero.
    den = kappa;
    den(den==0) = 1;
    x = sin(yaw)./den;
    x(:,kappa==0) = d;
    y = (1-cos(yaw))./den;
    b = round((atan2(y,x-arm)+2.35)/step)+1;
    blocked = d>=.6 & (b<1 | b>216 | hypot(x-arm,y)>reshape(rho(max(1,min(216,b))),size(x)));
    gap2 = min((x(:)-hits(:,1)').^2+(y(:)-hits(:,2)').^2,[],2);
    gap2 = reshape(min(1,gap2),size(x));
    ok = cumsum(blocked | gap2<.27^2 | abs(yaw)>1.65,1)==0;
    score = sum(.1*(.45+sqrt(gap2)).*ok.*(.32+.68*(d<=2)),1) ...
        -1.1*abs(steer)-1.6*abs(steer-previous);
    if policy~="noBearing", score = score-7*abs(steer-bearing); end
    [~,id] = max(score);
    sight = .1*sum(ok(:,id));
    cap = sqrt(.4^2+4*max(0,sight-.35))-.4;
    ref = cruise;
    if policy=="explore" || policy=="noBearing", ref = min(ref,cap); end
    wanted = steer(id);
    cmd = [previous+.60*(wanted-previous) min(3,max(-4,6*(ref-v))) wanted sight cap ref];
    if nargout>1
        info = struct('hits',hits,'bearing',bearing,'angle',steer,'score',score,...
            'x',x,'y',y,'id',id,'valid',ok,'clearance',sqrt(gap2));
    end
end
