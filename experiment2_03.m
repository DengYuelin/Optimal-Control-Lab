function [r,fig] = experiment2_03(visible,folder)
    % EXPERIMENT2_03   Does knowing the front wheel angle determine the yaw rate?
    %   [r,fig] = experiment2_03();                 % bundled logs, no WSL needed
    %   experiment2_03('on','results/lesson-2.3')    % use new steering pulses
    %   lab.racing.play_dynamics(r)               % examine a steering reversal
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    data = fullfile(fileparts(mfilename('fullpath')),'data','RCA2');
    if nargin<2, folder = data; end
    p = lab.racing.scenario();
    q = lab.racing.tire_params(p);
    models = ["kinematic","linear","bounded"];
    cases = lab.racing.timing_cases();
    cases = cases(ismember([cases.id],["servo","servo20"]));

    % Keep the measured inputs identical for all three predictions.
    % In a separate experiment, let each plant drive its own feedback loop.
    j = 0;
    for v = p.speeds
        for c = cases'
            j = j+1;
            prefix = "ini";
            if c.id=="servo20", prefix = c.id; end
            file = fullfile(data,sprintf('%s-%.1f.csv',prefix,v));
            a = lab.racing.read_ini(file,v,p,c);
            [traces(j),scores{j}] = compareYaw(a,c,q,models); %#ok<AGROW>
            for m = models
                sim = lab.racing.rollout(p,v,c,m);
                runs(j).(m) = sim; %#ok<AGROW>
            end
            runs(j).ini = a;
            outcomes{j} = compareLoops(runs(j),c,[models "ini"]); %#ok<AGROW>
        end
    end
    r.p = p;
    r.q = q;
    r.yaw = vertcat(scores{:});
    r.traces = traces;
    r.closed = vertcat(outcomes{:});
    r.runs = runs;
    [r.pulses,r.tests] = checkPulses(fullfile(folder,'steering-pulses.csv'),p,q,models);
    r = race_label(r,3);
    fig = lab.racing.plot_dynamics(r,visible);
    if nargout==0
        disp(r.yaw), disp(r.pulses), disp(r.closed)
    end
end

function [trace,row] = compareYaw(a,c,q,models)
    % Same interval and wrapped heading difference as experiment2_02.
    last = find(a.s>=27.9,1);
    assert(~isempty(last) && last>1,'Trace ends before the comparison point.')
    ix = (1:last-1)';
    angle = diff(a.X(1:last,3));
    trace.t = a.t(ix);
    trace.observed = atan2(sin(angle),cos(angle))/q.dt;
    row = table(a.vRef,c.periodMs,numel(ix),'VariableNames',{'target','periodMs','steps'});
    for m = models
        pred = lab.racing.predict_lateral(a.X(ix,4),a.actual(ix),q,m);
        trace.(m) = pred;
        row.(m) = rmse(pred.yawRate,trace.observed);
    end
    row.maxForceRatio = max(abs(trace.linear.force)./q.limit,[],'all','omitnan');
end

function rows = compareLoops(runs,c,names)
    rows = table();
    for m = names
        a = runs.(m);
        row = table(a.vRef,c.periodMs,m,a.status,a.t(end),a.s(end),max(a.s),...
            'VariableNames',{'target','periodMs','model','status','seconds','stopM','furthestM'});
        rows = [rows;row]; %#ok<AGROW>
    end
end

function [scores,tests] = checkPulses(file,p,q,models)
    log = readtable(file);
    t = (0:140)'*p.dt;
    assert(height(log)==4*numel(t),'Expected four complete steering tests.')
    j = 0;
    for v = p.speeds
        for amplitude = [.06 .32]
            a = log(log.target==v & log.amplitude==amplitude,:);
            k = (0:139)';
            cmd = amplitude*((k>=20 & k<40)-(k>=40 & k<80)+(k>=80 & k<100));
            assert(height(a)==numel(t) && all(abs(a.time-t)<1e-9) && ...
                all(abs(a.command(1:end-1)-cmd)<1e-9) && abs(a.vx(1)-v)<1e-6 && ...
                all(isfinite([a.vy a.yawRate]),'all'),'Unexpected pulse input or state.')
            j = j+1;
            test = struct('data',a);
            row = table(v,amplitude,'VariableNames',{'target','amplitude'});
            for m = models
                pred = lab.racing.predict_lateral(a.vx,a.wheel,q,m);
                test.(m) = pred;
                row.(m+"Rate") = rmse(pred.yawRate,a.yawRate);
                row.(m+"Vy") = rmse(pred.vy,a.vy);
            end
            ref = [test.linear.vy test.linear.yawRate test.bounded.vy test.bounded.yawRate];
            err = ref - [a.linearVy a.linearRate a.boundedVy a.boundedRate];
            assert(all(abs(err)<1e-9,'all'),'C++ and MATLAB predictions disagree.')
            row.cppMaxDiff = max(abs(err),[],'all');
            tests(j) = test; %#ok<AGROW>
            rows{j} = row; %#ok<AGROW>
        end
    end
    scores = vertcat(rows{:});
end
