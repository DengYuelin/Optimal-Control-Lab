function [r,fig] = experiment2_01(visible)
    % EXPERIMENT2_01   Lesson 2.1. One PID, two speeds, the same RCA2 bends.
    %   experiment2_01                       play the closed-loop comparison
    %   [r,fig] = experiment2_01('off');     inspect r.summary without waiting
    %   lab.racing.replay(r)              play again without re-simulating
    %   lab.racing.replay(r,'off','RCA2.mp4')   export a silent movie
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    p = lab.racing.scenario();

    % Only the speed setpoint changes. Each call starts with a fresh PID.
    runs = arrayfun(@(v) lab.racing.rollout(p,v),p.speeds);
    n = min(arrayfun(@(a) numel(a.grid),runs));
    summary = [score(runs(1),p,n); score(runs(2),p,n)];
    r = struct('p',p,'runs',runs,'summary',summary,'commonGrid',p.grid(1:n));
    if nargout==0, disp(summary); end
    r = race_label(r,1);
    fig = lab.racing.replay(r,visible);
end

function row = score(a,p,n)
    % Spatial accuracy on a common grid, actuator demands on actual ticks.
    rmsCm = NaN; peakCm = NaN; atM = NaN; meanSpeed = NaN;
    count = 0; hits = 0; rate = NaN;
    if n>0
        err = 100*a.errors(1:n);
        rmsCm = sqrt(mean(err.^2));
        [peakCm,k] = max(abs(err));
        atM = a.grid(k);
        meanSpeed = mean(a.speed(1:n));
        d = a.samples.delta_rad(a.samples.s_m>=p.grid(1) & a.samples.s_m<p.grid(n));
        count = numel(d);
        hits = nnz(d==p.steer(1) | d==p.steer(2));
        if count>1, rate = max(abs(diff(d)))/p.Ts; end
    end
    row = table(a.vRef,a.status,a.t(end),meanSpeed,rmsCm,peakCm,atM,...
        hits,count,rate,'VariableNames',{'targetMps','status','elapsedS',...
        'meanMps','rmsCm','peakCm','atM','saturated','ticks','maxStepRadPerS'});
end
