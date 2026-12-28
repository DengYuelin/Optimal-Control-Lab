function r = mission_score(r)
    % MISSION_SCORE   Judge each attempted lap independently of the driver.
    % Truth is used here for scoring. Actual INI contacts and the clearance
    % to a potentially distorted learned grid are separate quantities.
    a = r.ticks;
    names = ["explore";"base";"fast";"parked";"slow";"dropout"];
    n = numel(r.gate)-1;
    if r.gate(end)<numel(r.t), n = n+1; end
    labels = names(1:n);
    events = [true;a.action(2:end)~=a.action(1:end-1)];
    r.changes = a(events,{'t','action','v','target','fitM','gap','accepted','acc','appliedAcc'});
    idx = 1:4:numel(r.t)-1;
    q = r.truth(idx,1:3);
    r.locM = vecnorm(q(:,1:2)-[a.xHat a.yHat],2,2);
    r.wall = nan(size(r.t));
    r.trackingM = nan(size(a.t));
    distance = [0;cumsum(vecnorm(diff(r.truth(:,1:2)),2,2))];
    s = nan(size(a.t));
    if ~isempty(r.road)
        [s,d] = lab.racing.traffic_project(r.road,q(:,1:2));
        r.trackingM = d-a.refD;
        r.wall = lab.racing.body_gap(r.road.grid,r.truth(:,1:3),0,.50);
    end
    r.gap = lab.racing.traffic_gap(r.truth,r.other);
    result = strings(n,1);
    values = nan(n,11);
    for i = 1:n
        first = r.gate(i);
        complete = i<numel(r.gate);
        last = numel(r.t);
        if complete, last = r.gate(i+1); end
        jj = first:last;
        ii = idx>=first & idx<last;
        travelled = distance(last)-distance(first);
        % A repeated finish-line crossing without net forward progress
        % cannot qualify. Use the learned line only after exploration.
        if ~isempty(r.road)
            L = r.road.L;
            ds = mod(diff(s(ii))+L/2,L)-L/2;
            if sum(ds)<.95*L, complete = false; end
        end
        actor = r.gap(jj);
        if i>1, actor(1) = NaN; end  % the crossing belongs to the finishing lap
        collision = any(r.truth(jj,5)>0 | actor<=0);
        lapS = NaN;
        result(i) = "finished";
        if collision
            result(i) = "contact";
        elseif ~complete
            result(i) = r.status;
            if result(i)=="finished", result(i) = "short"; end
        else
            lapS = r.t(last)-r.t(first);
        end
        track = r.trackingM(ii);
        loc = r.locM(ii);
        values(i,:) = [r.t(first) r.t(last) lapS travelled collision ...
            min(r.wall(jj)) min(actor) 100*sqrt(mean(track.^2,'omitnan')) ...
            100*sqrt(mean(loc.^2,'omitnan')) sum(a.accepted(ii)==0) sum(a.action(ii)=="recover")];
    end
    r.summary = [table(labels,result,'VariableNames',{'lap','result'}) ...
        array2table(values,'VariableNames',{'startS','endS','lapS','lengthM','contact',...
        'wallM','gapM','rmsCm','locCm','rejected','recoverTicks'})];
    r.valid = sum(isfinite(r.summary.lapS));
    r.finishRate = r.valid/height(r.summary);
end
