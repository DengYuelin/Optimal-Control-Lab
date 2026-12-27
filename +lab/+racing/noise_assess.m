function [a,row] = noise_assess(log,p,d,mode,seed)
    % NOISE_ASSESS   Verify the observation contract before scoring the motion.
    a = log(log.mode==mode & log.seed==seed,:);
    n = height(a)-1;
    assert(n>1 && all(a.status(1:n)=="running") && ...
        ismember(a.status(end),["contact" "finished" "timeout"]),'Missing run or invalid status.')
    assert(max(abs(a.time(1:n)-(0:n-1)'*p.Ts))<1e-9 && ...
        a.time(end)>a.time(n) && a.time(end)<=n*p.Ts+1e-9,'Observation timestamps disagree.')
    states = a{:,4:8};
    assert(all(isfinite(states),'all') && all(isfinite(a{1:n,9:20}),'all') && ...
        all(isnan(a{end,9:20})),'Incomplete state, packet or control record.')
    truth = states(1:n,:);
    packet = a{1:n,9:13};
    tape = lab.racing.noise_tape(d,mode,seed,n);
    expected = truth + tape(:,1:5);
    expected(:,1:2) = expected(:,1:2)+tape(:,6).*[-sin(truth(:,3)) cos(truth(:,3))];
    assert(max(abs(packet-expected),[],'all')<1e-9,'lab:NoisePacket',...
        'Packet does not match the assigned noise tape.')
    sent = min(p.steer(2),max(p.steer(1),a.turn(1:n)+tape(:,7)));
    assert(max(abs(sent-a.applied(1:n)))<1e-9,'lab:NoiseActuator',...
        'Actuator disturbance does not match the tape.')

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
