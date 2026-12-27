function [r,fig] = experiment2_04(visible,folder)
    % EXPERIMENT2_04   Path-error feedback, curve feedforward and TVLQR on RCA2.
    %   [r,fig] = experiment2_04();                % bundled INI data
    %   lab.racing.replay(r.pairs(2))           % PID vs TVLQR, 2.4 m/s
    %   lab.racing.replay(r.feedforward(2))     % fixed K, without/with reference
    %   lab.racing.replay(r.gains(2))           % speed-matched LQR vs TVLQR
    %   experiment2_04('on','results/lesson-2.4')  % audit fresh C++ / INI logs
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    data = fullfile(fileparts(mfilename('fullpath')),'data','RCA2');
    if nargin<2, folder = fullfile(data,'tracking'); end
    p = lab.racing.scenario();
    cases = lab.racing.timing_cases();
    c = cases([cases.id]=="servo");
    r.p = p;
    rows = {};
    for j = 1:numel(p.speeds)
        v = p.speeds(j);
        d = lab.racing.tracking_design(p,v);
        r.design(j) = d;
        for mode = ["pid" d.modes]
            if mode=="pid"
                schedule = [];
                file = fullfile(data,sprintf('ini-%.1f.csv',v));
            else
                schedule = d.(mode);
                file = fullfile(folder,sprintf('%s-%.1f.csv',mode,v));
            end
            % Three independent closed loops, same speed PI and steering servo.
            for plant = ["kinematic" "linear" "ini"]
                if plant=="ini"
                    a = lab.racing.read_ini(file,v,p,c,schedule);
                else
                    a = lab.racing.rollout(p,v,c,plant,schedule);
                end
                r.runs(j).(plant).(mode) = a;
                rows{end+1} = score(a,plant,mode,p); %#ok<AGROW>
            end
        end
        b = r.runs(j).ini;
        r.pairs(j) = pair(p,b.pid,b.tv,["PID" "TVLQR"]);
        r.feedforward(j) = pair(p,b.fixed,b.feed,["固定 LQR" "固定 LQR + 前馈"]);
        r.gains(j) = pair(p,b.speed,b.tv,["分速度 LQR" "TVLQR"]);
    end
    r.straight = straightCost(p,r.design(2));
    r.summary = vertcat(rows{:});
    r.ini = r.summary(r.summary.plant=="ini",:);
    r = race_label(r,4);
    fig = lab.racing.plot_tracking(r,visible);
    if nargout==0, disp(r.straight), disp(r.ini); end
end

function costs = straightCost(p,d)
    % A controlled check of what "optimal" means. Same straight linear
    % plant at high speed, same 3 degree heading offset, no saturation.
    [A,B] = lab.racing.path_linearization(p,d.v,0);
    gains = [d.K0;d.K];
    parts = zeros(2,4);
    for i = 1:2
        z = [0;deg2rad(3);0];
        for k = 1:250
            u = -gains(i,:)*z;
            parts(i,:) = parts(i,:)+[(z.*(d.Q*z))' d.R*u^2];
            z = A*z+B*u;
        end
    end
    costs = array2table([p.speeds' parts sum(parts,2)],'VariableNames',...
        {'designSpeed','lateral','heading','wheel','command','total'});
end

function row = score(a,plant,mode,p)
    % Never give an incomplete run a full-section score.
    rmsCm = NaN;
    peakCm = NaN;
    meanSpeed = NaN;
    if a.status=="finished"
        [err,vx] = lab.racing.passages(a,p.grid);
        rmsCm = 100*sqrt(mean(err.^2));
        peakCm = 100*max(abs(err));
        meanSpeed = mean(vx);
    end
    delta = a.U(a.sample,1);
    row = table(plant,mode,a.vRef,a.status,a.t(end),a.s(end),rmsCm,peakCm,...
        meanSpeed,nnz(ismember(delta,p.steer)),numel(delta),...
        'VariableNames',{'plant','mode','target','status','seconds','stopM',...
        'rmsCm','peakCm','meanSpeed','saturated','ticks'});
end

function out = pair(p,first,second,labels)
    out.p = p;
    out.runs = [first second];
    out.labels = labels;
    out.summary = table([nnz(first.saturated);nnz(second.saturated)],...
        [numel(first.sample);numel(second.sample)],'VariableNames',{'saturated','ticks'});
end
