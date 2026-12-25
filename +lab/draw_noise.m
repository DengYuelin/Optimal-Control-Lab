function draws = draw_noise(p,seed)
    % DRAW_NOISE   Reuse the same exogenous draws for competing policies.
    % This local stream cannot change MATLAB's global random sequence.
    % Draw the force FIRST, so adding sensor noise keeps the plant draws.
    stream = RandStream('mt19937ar','Seed',seed);
    [nu,H] = size(p.Uref);
    ny = size(p.Hsensor,1);
    validateattributes(p.forceStd,{'double'},{'size',[nu 1],'finite','nonnegative'});
    validateattributes(p.sensorStd,{'double'},{'size',[ny 1],'finite','nonnegative'});
    draws.force = p.forceStd.*randn(stream,nu,H);
    % First reading has no random error. A fixed offset can still be present.
    draws.sensor = [zeros(ny,1),p.sensorStd.*randn(stream,ny,H)];
end
