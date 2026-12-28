function t = route_tracker(packet,diagnostic,nowS,mapId,version)
    % ROUTE_TRACKER   Adapt one metric path to the existing MATLAB and C++ trackers.
    % diagnostic=true is reserved for the forced infeasible comparison in 3.16.
    if nargin<2, diagnostic = false; end
    if nargin<3, nowS = 0; end
    if nargin<4, mapId = 1; end
    if nargin<5, version = 1; end
    reason = lab.racing.route_check(packet,nowS,mapId,version);
    assert(reason=="ok" || (diagnostic && reason=="steering"),'lab:RejectedPlan',...
        'Reference rejected at handoff (%s).',reason)
    p = lab.racing.sim1_parameters();
    rows = packet.rows;
    distance = rows(end,1);
    % A uniform schedule is required by track_step. Resample positions for the
    % +/-5 segment projection window, then restore exact polygon arc length.
    s = linspace(0,distance,ceil(distance/.05)+1)';
    a = lab.racing.opt_at(rows,s,packet.closed);
    xy = a(:,2:3);
    ds = vecnorm(diff(xy),2,2);
    assert(all(ds>1e-6),'lab:TrackerSpacing','Zero-length tracking segment.')
    p.s = [0;cumsum(ds)];
    p.xy = xy;
    p.ds = ds;
    p.tan = diff(xy)./ds;
    p.midS = p.s(1:end-1)+ds/2;
    p.midYaw = unwrap(atan2(p.tan(:,2),p.tan(:,1)));
    p.first = 1;
    p.pid = [0 0 0];
    p.pi = [5 1];
    [A,B] = lab.racing.path_linearization(p,1.6,0);
    K = lab.control.discrete_lqr(A,B,diag(1./[.05 .15 .25].^2),1/.30^2);
    t.p = p;
    t.s = linspace(0,p.s(end),numel(s))';
    source = interp1(p.s,s,t.s);
    ref = lab.racing.opt_at(rows,source,packet.closed);
    t.schedule = [t.s ref(:,[11 11]) repmat(K,numel(s),1)];
    t.v = ref(:,10);
    t.initial = rows(1,2:4);
    t.reason = reason;
    t.until = packet.until-nowS; % time remaining from this handoff
    t.version = version;
    t.mapId = mapId;
end
