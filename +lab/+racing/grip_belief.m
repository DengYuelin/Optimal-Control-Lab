function b = grip_belief(route,z)
    % GRIP_BELIEF   Optional two-hypothesis diagnostic, never fed back into INI.
    % Reconstruct yaw from estimated heading error and the map tangent.
    % Use disjoint 200 ms windows to reduce noise in the angular differences.
    assert(all(abs(diff(z.t)-.04)<1e-6),'lab:Clock','Expected uniform 40 ms samples.')
    p = lab.racing.opt_at(route,z.sh,true);
    yaw = unwrap(z.ph+p(:,4));
    first = (1:5:height(z)-5)';
    block = first+(0:4);
    observed = (yaw(first+5)-yaw(first))/.2;
    v = max(.1,z.vh);
    rate = v.*tan(z.dh)/.256;
    response = @(mu) sign(rate).*min(abs(rate),mu*9.81./v);
    low = response(.44);
    high = response(.75);
    low = mean(low(block),2);
    high = mean(high(block),2);
    % Equal priors and a common assumed 0.45 rad/s model error.
    logRatio = ((observed-high).^2-(observed-low).^2)/(2*.45^2);
    pLow = 1./(1+exp(-cumsum(logRatio)));
    b = table(z.t(first+5),observed,low,high,logRatio,pLow,...
        'VariableNames',{'endTime','yawRate','low','high','logRatio','pLow'});
end
