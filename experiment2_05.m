function [r,fig] = experiment2_05(visible,folder)
    % EXPERIMENT2_05   Separate observation, actuator and prediction errors.
    %   [r,fig] = experiment2_05();                  % bundled C++ / INI observations
    %   experiment2_05('on','results/lesson-2.5')    % audit a fresh WSL experiment
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2
        folder = fullfile(fileparts(mfilename('fullpath')),'data','RCA2','observations');
    end
    p = lab.racing.scenario();
    d = lab.racing.noise_design(p);
    log = readtable(fullfile(folder,'observations.csv'),'TextType','string');
    expected = ["mode","seed","time","x","y","yaw","vx","wheel",...
        "xObs","yObs","yawObs","vxObs","wheelObs","sObs","eyObs","epsiObs",...
        "turn","acc","applied","yawNext10","status"];
    assert(isequal(string(log.Properties.VariableNames),expected),'Unexpected CSV schema.')
    r.p = p;
    r.design = d;
    rows = {};
    prototype = zeros(numel(d.cases),2);
    for j = 1:numel(d.seed)
        seed = d.seed(j);
        modes = d.cases;
        if j>1, modes = d.gaussian; end
        for mode = modes
            [a,row] = lab.racing.noise_assess(log,p,d,mode,seed);
            r.runs(j).(mode) = a;
            if j==1
                ref = lab.racing.noisy_run(p,d,mode,seed);
                r.matlab.(mode) = ref;
                prototype(d.cases==mode,:) = scores(ref,p);
            end
            rows{end+1} = row; %#ok<AGROW>
        end
    end
    r.prototype = table(d.cases',prototype(:,1),prototype(:,2),...
        'VariableNames',{'mode','trueCm','commandDiffRad'});
    r.summary = vertcat(rows{:});
    assert(sum(r.summary.ticks+1)==height(log),'Unexpected extra experiments.')
    r = race_label(r,5);
    fig = lab.racing.plot_noise(r,visible);
    if nargout==0
        disp(r.design.search)
        disp(r.prototype)
        disp(r.summary)
    end
end

function pair = scores(a,p)
    % Same spatial scoring grid as the INI audit, using controller ticks.
    pose = [a.truth;a.endState];
    x = [pose(:,1:2)-p.lr*[cos(pose(:,3)) sin(pose(:,3))] pose(:,3:4)];
    prev = p.first;
    n = size(x,1);
    truth = struct('X',x,'s',zeros(n,1),'ey',zeros(n,1));
    for k = 1:n
        [truth.s(k),truth.ey(k),~,prev] = lab.racing.project(x(k,:),p,prev);
    end
    pair = [NaN rms(diff(a.sample(:,10)))];
    if a.status=="finished"
        pair(1) = 100*rms(lab.racing.passages(truth,p.grid));
    end
end
