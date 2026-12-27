function results = cartpole_noise(p,allRaw)
    % CARTPOLE_NOISE   Pair process draws, then vary state information.
    process = lab.cartpole.calibration(p.obj_simu,p.dt);
    known = process;
    known.stochastic = true;
    additive = known;
    additive.forceStd = 0;
    wrong = known;
    wrong.forceStd = 2*known.forceStd;

    %% Compare four assumptions. The real process law stays fixed.
    plans = lab.cartpole.design_policy("iLQR",p);
    plans(2) = lab.cartpole.design_policy("Additive only",p,additive);
    plans(3) = lab.cartpole.design_policy("iLQG",p,known);
    plans(4) = lab.cartpole.design_policy("Twice the motor std",p,wrong);
    additiveGainError = max(abs(plans(1).K-plans(2).K),[],'all');
    seeds = 9001:9020;
    [summary,trials] = lab.cartpole.evaluate_cartpole(plans,p.Xref,p.obj_simu,p.dt,process,seeds);

    %% Change the information at execution without replanning
    [sensors,sensorTrials] = lab.cartpole.sensor_trials(plans([1 3]),p,seeds,allRaw);
    noisy = process;
    noisy.mnoise = true;
    noisy.sensorStd = 0.02;
    raw = lab.cartpole.trace(plans(1),p,noisy);
    noisy.ekf = true;
    filtered = lab.cartpole.trace(plans(1),p,noisy);
    results = struct('plans',plans,'additiveGainError',additiveGainError,...
        'summary',summary,'trials',trials,'sensors',sensors,'sensorTrials',sensorTrials,...
        'raw',raw,'filtered',filtered,'tseq',p.tseq);
end
