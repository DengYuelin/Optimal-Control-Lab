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

    [a,row] = lab.racing.tracking_score(a,p,d);
end
