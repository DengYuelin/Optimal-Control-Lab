function [r,fig] = experiment2_02(visible,folder)
    % EXPERIMENT2_02   Can actuator dynamics explain the two crashes in lesson 2.2?
    %   experiment2_02                          use recorded INI data
    %   [r,f] = experiment2_02('off');          run the MATLAB experiments
    %   lab.racing.replay(r.pairs(1))        INI at 1.2 m/s, 20 ms vs 40 ms
    %   experiment2_02('on','results/lesson-2.2')  audit a fresh WSL timing run
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = ''; end
    p = lab.racing.scenario();
    cases = lab.racing.timing_cases();

    % 1. Check commands and reconstruct wheel motion from measured inputs.
    [ini,pairs] = inspectINI(p,cases,folder);
    % 2. Close the loop on the bicycle, changing one item per comparison.
    rows = cell(numel(cases),2);
    for i = 1:numel(cases)
        for j = 1:2
            a = lab.racing.rollout(p,p.speeds(j),cases(i));
            models.(cases(i).id)(j) = a;
            rows{i,j} = metrics(a,cases(i),p);
        end
    end
    summary = vertcat(rows{:});
    r = struct('p',p,'cases',cases,'models',models,'summary',summary,...
        'ini',ini,'pairs',pairs,'yaw',checkYaw(p,pairs));
    r = race_label(r,2);
    fig = lab.racing.plot_timing(r,visible);
    if nargout==0
        fields = {'id','target','status','seconds','stopM','first5cmM','missed'};
        disp('Kinematic bicycle'), disp(summary(:,fields))
        disp('C++ / INI'), disp(ini(:,fields))
    end
end

function [ini,pairs] = inspectINI(p,cases,folder)
    % Bundled examples include both speeds at 20 and 40 ms. The remaining
    % INI cases are summarized in the CSV. A live run checks all ten files.
    live = strlength(folder)>0;
    if ~live
        root = fileparts(mfilename('fullpath'));
        folder = fullfile(root,'data','RCA2');
        ini = readtable(fullfile(folder,'timing-summary.csv'),'TextType','string');
    end
    rows = {};
    for j = 1:2
        pair = struct('p',p,'periods',[20 40]);
        for c = cases([cases.mode]=="servo")'
            if ~live && ~ismember(c.id,["servo","servo20"]), continue; end
            v = p.speeds(j);
            prefix = c.id;
            if ~live && c.id=="servo", prefix = "ini"; end
            file = fullfile(folder,sprintf('%s-%.1f.csv',prefix,v));
            a = lab.racing.read_ini(file,v,p,c);

            % Open-loop replay. Use one initial angle and no later correction.
            a.reconstructed = zeros(size(a.actual));
            a.reconstructed(1) = a.actual(1);
            for k = 1:numel(a.t)-1
                a.reconstructed(k+1) = lab.racing.steer_step(...
                    a.reconstructed(k),a.applied(k,1),p,"servo");
            end
            err = max(abs(a.reconstructed-a.actual));
            assert(err<1e-6,'The measured wheel angle does not match sim1.')
            row = metrics(a,c,p);
            row.maxCmdDiff = max(a.maxDiff(4:5));
            row.maxWheelDiff = err;
            row.medianCallUs = NaN;
            if ~isempty(a.callUs), row.medianCallUs = median(a.callUs); end
            rows{end+1} = row; %#ok<AGROW>
            if c.id=="servo" || c.id=="servo20"
                pair.(c.id) = a;
            end
        end
        pair.runs = [pair.servo20 pair.servo];
        pair = rmfield(pair,{'servo20','servo'});
        pairs(j) = pair; %#ok<AGROW>
    end
    if live
        ini = vertcat(rows{:});
        writetable(ini,fullfile(folder,'timing-summary.csv'))
    end
    for j = 1:2
        idx = ini.target==p.speeds(j);
        pairs(j).summary = [ini(idx & ini.id=="servo20",:);ini(idx & ini.id=="servo",:)];
    end
end

function row = metrics(a,c,p)
    tick = a.sample;
    sat = ismember(a.U(tick,1),p.steer);
    rate = ismember(c.mode,["rate","servo"]) & abs(diff(a.actual))>=3.2*p.dt-1e-6;
    % Times refer to the start of the affected step, never the next sample.
    row = table(c.id,a.vRef,c.periodMs,c.delayMs,a.status,a.t(end),a.s(end),...
        max(a.s),100*max(abs(a.ey)),first(a.s,abs(a.ey)>.05),...
        first(a.t(1:end-1),rate),first(a.t(tick),sat),first(a.t,abs(a.ey)>.05),...
        sum(sat),numel(tick),double(~isempty(a.missed)),...
        'VariableNames',{'id','target','periodMs','delayMs','status','seconds',...
        'stopM','furthestM','peakCm','first5cmM','rateTime','angleTime',...
        'errorTime','saturated','ticks','missed'});
end

function yaw = checkYaw(p,pairs)
    % A one-step countercheck on the same initial section with observed
    % speed AND wheel angle. Never use the commanded angle here.
    rows = zeros(4,4);
    for j = 1:2
        for k = 1:2
            a = pairs(j).runs(k);
            stop = find(a.s>=27.9,1);
            if isempty(stop)
                rows(2*j+k-2,:) = [a.vRef pairs(j).periods(k) 0 NaN];
                continue
            end
            idx = 1:stop-1;
            dpsi = diff(a.X(:,3));
            observed = atan2(sin(dpsi(idx)),cos(dpsi(idx)))/p.dt;
            predicted = a.X(idx,4).*tan(a.actual(idx))/p.L;
            rows(2*j+k-2,:) = [a.vRef pairs(j).periods(k) numel(idx) ...
                sqrt(mean((observed-predicted).^2))];
        end
    end
    yaw = array2table(rows,'VariableNames',{'target','periodMs','steps','rmsRadPerS'});
end

function result = first(values,mask)
    k = find(mask,1);
    if isempty(k), result = NaN; else, result = values(k); end
end
