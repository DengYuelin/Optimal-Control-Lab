function draws = draw_noise(p,seed)
    % DRAW_NOISE   Reuse the same exogenous draws for competing policies.
    % This local stream cannot change MATLAB's global random sequence.
    % Draw the force FIRST, so adding sensor noise keeps the plant draws.
    stream = RandStream('mt19937ar','Seed',seed);
    [nu,H] = size(p.Uref);
    nx = numel(p.x0);
    validateattributes(p.forceStd,{'double'},{'size',[nu 1],'finite','nonnegative'});
    validateattributes(p.sensorStd,{'double'},{'size',[nx 1],'finite','nonnegative'});
    draws.force = p.forceStd.*randn(stream,nu,H);
    % Here the initial state is known. Observe each successor after motion.
    draws.sensor = [zeros(nx,1),p.sensorStd.*randn(stream,nx,H)];
end
