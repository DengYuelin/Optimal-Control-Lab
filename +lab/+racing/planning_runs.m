function runs = planning_runs(batch,group,folder)
    % PLANNING_RUNS   Verify C++ against MATLAB on the recorded inputs, then score.
    % INI checks its original walls online. The temporary obstacle and the
    % learned track boundaries are checked in the launch frame during replay.
    if nargin<3 || strlength(string(folder))==0
        root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
        folder = fullfile(root,'data','RCA2','planning');
    end
    log = readtable(fullfile(folder,group+".csv"),'TextType','string','VariableNamingRule','preserve');
    assert(isequal(string(log.Properties.VariableNames),...
        ["id","t","xR","yR","psi","v","delta","s","ey","epsi","ref","steer","acc",...
        "sent","appliedAcc","wall","end"]) && ...
        isequal(unique(log.id,'stable'),[batch.cases.id]'),'lab:PlanningData','Check case IDs and fields.')
    runs = cell(numel(batch.cases),1);
    for i = 1:numel(batch.cases)
        trial = batch.cases(i);
        a = log(log.id==trial.id,:);
        t = trial.tracker;
        p = t.p;
        dt = p.Ts;
        if group=="detours", dt = p.dt; end
        assert(a.t(1)==0 && all(abs(diff(a.t(1:end-1))-dt)<1e-8) && ...
            a.t(end)>a.t(end-1) && a.t(end)-a.t(end-1)<=dt+1e-8 && ...
            all(isfinite(a{:,2:7}),'all') && all(a.("end")==[zeros(height(a)-1,1);1]) && ...
            all(isnan(a{end,11:15})) && all(a.wall(1:end-1)==0),...
            'lab:PlanClock','Inconsistent state or terminal record.')
        ticks = (1:round(p.Ts/dt):height(a)-1)';
        assert(isequal(find(isfinite(a.steer)),ticks) && ...
            all(isfinite(a{ticks,8:15}),'all'),'lab:PlanningTicks','Missing control decision.')
        vref = interp1(t.s,t.v,min(t.s(end),max(0,a.s(ticks))));
        projection = zeros(numel(ticks),5);
        last = 1;
        memory = [];
        states = a{ticks,3:7};
        for k = 1:numel(ticks)
            x = states(k,:);
            [s,ey,~,last] = lab.racing.project(x,p,last);
            epsi = lab.racing.heading_error(s,x(3),p,last);
            [cmd,memory] = lab.racing.controller(ey,x(4),vref(k),p,memory);
            cmd(1) = lab.racing.track_step(t.schedule,s,ey,epsi,x(5),p);
            projection(k,:) = [s ey epsi cmd];
        end
        held = [zeros(trial.delay,2);projection(1:end-trial.delay,4:5)];
        applied = repelem(held,round(p.Ts/dt),1);
        replay = max([max(abs(projection-a{ticks,[8:10 12:13]}),[],'all'),...
            max(abs(vref-a.ref(ticks))),max(abs(applied(1:height(a)-1,:)-a{1:end-1,14:15}),[],'all')]);
        assert(replay<1e-6,'lab:PlanMismatch','%s replay mismatch %.4g. Check plans and records.',trial.id,replay)
        gap = lab.racing.body_gap(batch.grid,a{:,3:5},0);
        status = "timeout";
        if a.s(end)>=t.s(end)-1e-7, status = "finished"; end
        j = find(gap<=0 | a.wall~=0,1);
        if ~isempty(j)
            a = a(1:j,:);
            gap = gap(1:j);
            status = "contact";
        end
        tick = ticks(ticks<height(a));
        r.id = trial.id;
        r.status = status;
        r.X = a{:,3:6};
        r.wheel = a.delta;
        r.t = a.t;
        r.gap = gap;
        r.replay = replay;
        r.ticks = a(tick,:);
        r.rmsCm = 100*sqrt(mean(a.ey(tick).^2));
        r.peakCm = 100*max(abs(a.ey(tick)));
        r.sat = sum(a.steer(tick)>=p.steer(2)-1e-7 | a.steer(tick)<=p.steer(1)+1e-7);
        r.rate = NaN;
        if group=="detours", r.rate = sum(abs(diff(a.delta))>=3.2*p.dt-1e-6); end
        runs{i} = r;
    end
end
