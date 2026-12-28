function pred = traffic_predict(road,track,t,mode)
    % TRAFFIC_PREDICT   Forecast a tracked car centre, never the rear axle.
    % t is seconds ahead. Only the road lookup wraps at the lap seam.
    % sigmaS, sigmaD and halfS, halfD are metric lengths in the local road frame.
    arguments
        road (1,1) struct
        track (1,1) struct
        t double {mustBeVector,mustBeFinite,mustBeReal,mustBeNonnegative}
        mode (1,1) string {mustBeMember(mode,["lane","cv"])} = "lane"
    end
    assert(track.valid,'lab:TrafficTrack','Need a confirmed, unexpired track.')
    t = t(:);
    x = track.x(:);
    [s0,d0,yaw] = lab.racing.traffic_project(road,x(1:2)');
    tangent = [cos(yaw) sin(yaw)];
    normal = [-sin(yaw) cos(yaw)];
    vel = x(3:4);
    if mode=="lane"
        % Follow the tangent, retain short lateral manoeuvres, then settle.
        r = lab.racing.opt_at(road.rows,s0,true);
        along = tangent*vel/max(.5,1-r(5)*d0);
        cross = normal*vel;
        decay = exp(-t/.45);
        gain = .45*(1-decay);
        s = s0+along*t;
        d = d0+cross*gain;
        pose = lab.racing.traffic_pose(road,s,d);
        pose(t==0,1:2) = repmat(x(1:2)',nnz(t==0),1);
        yaw = pose(:,3);
        r = lab.racing.opt_at(road.rows,s,true);
        if norm(vel)>.10
            pose(:,3) = yaw+atan2(cross*decay,along*(1-r(:,5).*d));
        end
        % Approximate uncertainty in a frame transported with the road.
        J = [repmat(tangent,numel(t),1) t*tangent];
        K = [repmat(normal,numel(t),1) gain*normal];
    else
        xy = x(1:2)'+t*vel';
        [s,d,yaw] = lab.racing.traffic_project(road,xy);
        s = s0+mod(s-s0+road.L/2,road.L)-road.L/2;
        pose = [xy yaw];
        if norm(vel)>.10, pose(:,3) = atan2(vel(2),vel(1)); end
        tangent = [cos(yaw) sin(yaw)];
        normal = [-sin(yaw) cos(yaw)];
        J = [tangent t.*tangent];
        K = [normal t.*normal];
    end
    % The filter has already propagated P to now, including missed frames.
    % Add only the future displacement from a persistent acceleration error.
    drift = t.*(track.age+.5*t);
    pred.t = t;
    pred.pose = pose;
    pred.s = s;
    pred.d = d;
    pred.yaw = yaw;
    pred.sigmaS = sqrt(max(0,sum((J*track.P).*J,2))+(.14*drift).^2);
    pred.sigmaD = sqrt(max(0,sum((K*track.P).*K,2))+(.07*drift).^2);
    p = lab.racing.sim1_parameters();
    a = abs(cos(pose(:,3)-yaw));
    b = abs(sin(pose(:,3)-yaw));
    pred.halfS = .5*(p.length*a+p.width*b)+2*pred.sigmaS;
    pred.halfD = .5*(p.width*a+p.length*b)+2*pred.sigmaD;
end
