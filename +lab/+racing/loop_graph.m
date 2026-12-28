function g = loop_graph(a,scan)
    % LOOP_GRAPH   Recognize a return to the starting scan, then relax keyframes.
    % All poses are rear-axle [x y yaw] in the launch frame. Neither the
    % simulator map nor lap progress enters the detector or optimizer.
    n = numel(scan.t);
    assert(n>=2 && isequal(size(a.pose),[n 3]) && all(isfinite(a.pose),'all') && ...
        ~isempty(a.key) && a.key(1)==1 && all(diff(a.key)>0) && a.key(end)<=n && ...
        all(diff(scan.t)>0) && isequal(size(scan.range),[n numel(scan.angle)]) && ...
        norm(a.pose(1,:))<1e-8,'lab:LoopInput','Expected ordered scans and launch-relative poses.')
    [g.evidence,g.verified,g.measurement] = detect(a,scan);
    g.frame = height(g.evidence);
    g.before = a.pose(1:g.frame,:);
    g.after = g.before;
    g.key = unique([a.key(a.key<=g.frame);g.frame]);
    g.falsePose = [];
    g.robust = [];
    g.falseFrame = NaN;
    if ~g.verified, return; end

    % Stress test only. Among remote, older scans, deliberately choose a
    % visually similar frame and FORCE it onto the start at zero offset.
    % Keep the keyframes and all chain measurements identical across graphs.
    e = g.evidence;
    remote = g.key(e.travelM(g.key)>=12 & e.priorM(g.key)>6 & isfinite(e.signatureM(g.key)));
    if ~isempty(remote)
        [~,j] = min(e.signatureM(remote));
        g.falseFrame = remote(j);
    end
    [g.after,g.solve] = relax(g,g.frame,g.measurement,false);
    if ~isempty(remote)
        [g.falsePose,g.badSolve] = relax(g,g.falseFrame,[0 0 0],false);
        [g.robust,g.robustSolve] = relax(g,g.falseFrame,[0 0 0],true);
    end
end

function [e,verified,q] = detect(a,scan)
    % Begin a search only after physically leaving the launch neighbourhood.
    % Compare clipped, yaw-shifted range signatures before running full ICP.
    t = scan.t(:);
    n = numel(t);
    travelM = [0;cumsum(vecnorm(diff(a.pose(:,1:2)),2,2))];
    priorM = vecnorm(a.pose(:,1:2),2,2);
    priorYaw = atan2(sin(a.pose(:,3)),cos(a.pose(:,3)));
    angle = scan.angle(:);
    b = numel(angle);
    reference = scan.range(1,:);
    da = median(diff(angle));
    shifts = (-floor(.30/da):floor(.30/da))';
    bins = 1+max(shifts):b-max(shifts);
    ref = reference(bins+shifts);
    signatureM = inf(n,1);
    candidate = false(n,1);
    pairs = zeros(n,1);
    fitM = nan(n,1);
    ratio = nan(n,1);
    match = nan(n,3);
    streak = zeros(n,1);
    target = [];
    verified = false;
    q = [];
    for k = 1:n
        if travelM(k)<12, continue; end
        rho = scan.range(k,:);
        if any(~isfinite([rho reference])) || any([rho reference]<=0), continue; end
        cost = mean(min(abs(min(ref,9)-min(rho(bins),9)),1),2);
        [signatureM(k),j] = min(cost);
        if priorM(k)>4 || abs(priorYaw(k))>.8 || signatureM(k)>.38, continue; end
        candidate(k) = true;
        if isempty(target)
            ids = a.key(a.key<k & travelM(a.key)<=4);
            target = initialWalls(a,scan,ids);
        end
        if isempty(target), continue; end
        % Approximate forward offset from the returns near the original
        % forward axis. The initial wall patch supplies the final SE(2) fit.
        same = bins+shifts(j);
        ahead = abs(angle(same))<.13;
        dx = median(reference(same(ahead))-rho(bins(ahead)));
        seed = [min(1.5,max(-1.5,dx)) 0 shifts(j)*da];
        [x,info] = lab.racing.icp_match(target,seed,angle,rho);
        pairs(k) = info.n;
        fitM(k) = info.rms;
        ratio(k) = info.ratio;
        if ~info.ok || info.n<.75*b || info.rms>.06 || info.ratio<.01 || ...
                norm(x(1:2))>1.25 || abs(x(3))>.4
            continue
        end
        match(k,:) = x;
        streak(k) = 1;
        if streak(k-1)>0
            % Agreement of two *relative* steps, independent of frame origin.
            d = increment(match(k-1,:),x)-increment(a.pose(k-1,:),a.pose(k,:));
            if norm(d(1:2))<.08 && abs(d(3))<.04
                streak(k) = streak(k-1)+1;
            end
        end
        if streak(k)>=3 && x(1)>=0
            verified = true;
            q = x;
            break
        end
    end
    e = table(t,travelM,priorM,priorYaw,signatureM,candidate,pairs,fitM,ratio,match,streak);
    e = e(1:k,:);
end

function target = initialWalls(a,scan,ids)
    p = lab.racing.sim1_parameters();
    pts = cell(numel(ids),1);
    for j = 1:numel(ids)
        k = ids(j);
        rho = scan.range(k,:)';
        use = isfinite(rho) & rho>0 & rho<12;
        pts{j} = lab.racing.scan_points(repmat(a.pose(k,:),nnz(use),1),...
            scan.angle(use),rho(use),[p.lr+p.lidarX 0 0]);
    end
    xy = vertcat(pts{:});
    target = [];
    if size(xy,1)<12, return; end
    [~,~,id] = unique(floor(xy/.05),'rows');
    target = lab.racing.slam_cloud([accumarray(id,xy(:,1),[],@mean) accumarray(id,xy(:,2),[],@mean)]);
end

function d = increment(x,y)
    v = y-x;
    c = cos(x(3)); s = sin(x(3));
    d = [v(1:2)*[c -s;s c] atan2(sin(v(3)),cos(v(3)))];
end

function [dense,report] = relax(g,k,measurement,robust)
    nodes = g.before(g.key,:);
    [fixed,report] = lab.racing.loop_optimize(nodes,find(g.key==k),measurement,robust);
    % For display and ray reintegration, interpolate node corrections on
    % the physical timeline. Each keyframe retains its optimized pose.
    t = g.evidence.t;
    dense = g.before+interp1(t(g.key),fixed-nodes,t,'linear');
end
