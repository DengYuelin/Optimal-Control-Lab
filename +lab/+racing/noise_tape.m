function tape = noise_tape(d,mode,seed,n)
    % NOISE_TAPE   Fixed exogenous errors. No dependency on the vehicle trajectory.
    % Columns: five global measurement errors, body-left offset, actuator error.
    rngLocal = RandStream('mt19937ar','Seed',seed);
    w = randn(rngLocal,5,n)';
    tape = zeros(n,7);
    switch mode
        case "oracle"         % true observations for the diagnostic control
        case "actuator"       % disturbed plant input, clean measurements
            tape(:,7) = .04*sign(w(:,1));
        case "white"          % body-left error randomly changes sign
            tape(:,6) = .02*sign(w(:,1));
        case "bias"           % same magnitude and a constant sign
            tape(:,6) = .02;
        case {"gaussian","quiet","budget"}
            tape(:,1:5) = w.*d.sigma;
        otherwise
            error('lab:NoiseCase','Unknown observation experiment.')
    end
end
