function [a,row] = tracking_score(a,p,d)
    % TRACKING_SCORE   Replay C++ estimates, then score independent 2.6 / 3.9 runs.
    mode = a.mode(1);
    seed = a.seed(1);
    n = height(a)-1;
    states = a{:,4:8};
    packet = a{1:n,9:13};
    % Recompute the C++ command using only estimated states and the map.
    schedule = d.base;
    if isfield(d.schedules,mode), schedule = d.schedules.(mode); end
    memory = [];
    outputs = zeros(n,5);
    for i = 1:n
        [cmd,memory,match] = lab.racing.noisy_step(packet(i,:),p,d.v,schedule,memory);
        outputs(i,:) = [match cmd];
    end
    maxDiff = max(abs(outputs-a{1:n,14:18}),[],'all');
    assert(maxDiff<1e-6,'lab:NoiseReplay',...
        'The recorded C++ action is not reproducible from its observed input.')

    % Separate truth cursor and scoring. Never use the controller projection.
    a.s = zeros(n+1,1);
    a.ey = zeros(n+1,1);
    prev = p.first;
    rear = [states(:,1:2)-p.lr*[cos(a.yaw) sin(a.yaw)] a.yaw a.vx];
    assert(norm(rear(1,:)-p.x0,inf)<1e-6,'Initial state changed.')
    for i = 1:n+1
        [a.s(i),a.ey(i),~,prev] = lab.racing.project(rear(i,:),p,prev);
    end
    trueCm = NaN;
    if a.status(end)=="finished"
        assert(a.s(end)>=p.grid(end),'Finish not reached.')
        scoring = struct('s',a.s,'ey',a.ey,'X',rear);
        trueCm = 100*rms(lab.racing.passages(scoring,p.grid));
    end
    angle = a.yawNext10(1:n)-a.yaw(1:n);
    residual = atan2(sin(angle),cos(angle))/p.dt-a.vx(1:n).*tan(a.wheel(1:n))/p.L;
    row = table(mode,seed,a.status(end),a.time(end),n,trueCm,...
        100*rms(a.eyObs(1:n)-a.ey(1:n)),rms(diff(a.turn(1:n))),...
        rms(a.applied(1:n)-a.turn(1:n)),rms(residual),maxDiff,...
        'VariableNames',{'mode','seed','status','seconds','ticks','trueCm',...
        'observationCm','commandDiffRad','actuatorRad','yawResidual','maxDiff'});
end
