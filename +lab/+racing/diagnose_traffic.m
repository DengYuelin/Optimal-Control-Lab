function [runs,summary,timeline] = diagnose_traffic()
    % DIAGNOSE_TRAFFIC   Match leader scripts, then audit the cut-in by time.
    % Keep physical scoring and future truth outside both decision loops.
    road = lab.racing.traffic_road();
    scene = ["slow";"slow";"shift";"shift"];
    mode = ["guard";"roll";"guard";"roll"];
    runs = cell(4,1);
    status = strings(4,1);
    progressM = nan(4,1);
    gapM = nan(4,1);
    gainM = nan(4,1);
    for j = 1:4
        a = lab.racing.traffic_run(scene(j),mode(j),2);
        runs{j} = a;
        status(j) = a.status;
        gapM(j) = min(a.gap);
        % Compare only complete six-second trials, not truncated distances.
        if a.status=="finished"
            s = lab.racing.traffic_project(road,a.X([1 end],1:2));
            progressM(j) = mod(diff(s)+road.L/2,road.L)-road.L/2;
        end
        if mod(j,2)==0 && isfinite(progressM(j-1)) && isfinite(progressM(j))
            assert(isequal(a.leader,runs{j-1}.leader) && isequal(a.t,runs{j-1}.t),...
                'lab:DiagnosisPair','The leader or the physical clock changed.')
            gainM(j) = progressM(j)-progressM(j-1);
        end
    end
    summary = table(scene,mode,status,progressM,gapM,gainM);
    timeline = audit(road,runs{4});
end

function timeline = audit(road,a)
    % Replay through the first return to following, preserving warm-up history.
    p = road.p;
    step = round(p.Ts/p.dt);
    horizon = 12;
    u = a.ticks;
    k = find(u.action=="abort",1);
    assert(~isempty(k),'lab:DiagnosisWindow','Expected the 3.24 cut-in and withdrawal.')
    rows = (max(1,k-5):k+a.delay)';
    [~,ego,lead] = lab.racing.traffic_scene(a.scene,(-10:-1)'*p.Ts);
    track = [];
    for i = 1:size(ego,1)
        scan = lab.racing.traffic_scan(road,ego(i,1:3),lead(i,1:3));
        track = lab.racing.traffic_track(road,ego(i,1:3),scan,track,p.Ts);
    end
    forecast = nan(rows(end),3);
    for i = 1:rows(end)
        j = 1+(i-1)*step;
        scan = lab.racing.traffic_scan(road,a.X(j,1:3),a.leader(j,1:3));
        [track,obs] = lab.racing.traffic_track(road,a.X(j,1:3),scan,track,p.Ts);
        if obs.match>0
            [~,forecast(i,1)] = lab.racing.traffic_project(road,obs.centres(obs.match,:));
        end
        if track.valid
            pred = lab.racing.traffic_predict(road,track,[0;horizon*p.Ts],"lane");
            forecast(i,2:3) = pred.d';
        end
    end
    % Append truth after forecasting. It belongs to the *future* time in
    % predS. A current command first reaches the plant in applyS.
    j = 1+(rows-1+horizon)*step;
    poses = a.leader(j,1:3);
    centre = poses(:,1:2)+p.lr*[cos(poses(:,3)) sin(poses(:,3))];
    [~,truthM] = lab.racing.traffic_project(road,centre);
    timeline = u(rows,{'t','passGap','exitGap','action','acc','appliedAcc'});
    timeline.obsS = u.t(rows)-u.age(rows);
    timeline.measuredM = forecast(rows,1);
    timeline.estimateM = forecast(rows,2);
    timeline.predS = a.t(j);
    timeline.forecastM = forecast(rows,3);
    timeline.truthM = truthM;
    timeline.applyS = u.t(rows+a.delay);
    timeline.executed = u.appliedAcc(rows+a.delay);
    assert(isequal(timeline.acc,timeline.executed),'lab:DiagnosisQueue','Command timing mismatch.')
end
