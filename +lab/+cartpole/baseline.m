function b = baseline(p,history,nTrials)
    % BASELINE   Reproduce the calibrated GP-iLQG experiment.
    % Supply a saved training history to inspect it without refitting.
    if nargin<1, p = lab.cartpole.reference(); end
    process = lab.cartpole.calibration(p.obj_simu,p.dt);
    if nargin<2 || isempty(history)
        [~,~,~,~,~,history] = lab.cartpole.GP_iLQG(p.Xref',p.Uref,p.maxiter,p.rounds,process);
    end
    if nargin<3, nTrials = 20; end
    validateattributes(nTrials,{'numeric'},{'scalar','positive','integer','finite'})
    assert(numel(history)>=2,'A final replan needs at least one training rollout.')
    model = history(end).GP;
    initial = lab.cartpole.design_policy("iLQR",p);
    plans = policy("iLQR",initial);
    plans(2) = policy("iLQG",history(1));
    for j=2:numel(history)
        plans(j+1) = policy("GP round "+(j-1),history(j));
    end

    %% The same mean and seed, with GP dispersion removed
    ablate = process;
    ablate.useVariance = false;
    ablate.seed = policy("seed",history(end-1));
    [X,U,~,K] = lab.cartpole.Robust_iLQG(p.Xref',p.Uref,p.maxiter,model,ablate);
    plans(end+1) = struct('name',"GP mean only",'X',X,'U',U,'K',K);
    oracle = process;
    oracle.model = lab.cartpole.test_plant();
    oracle.stochastic = true;
    plans(end+1) = policy("Known plant",lab.cartpole.design_policy("Known plant",p,oracle));

    %% Report the full-state and noisy-sensor comparisons separately
    seeds = 9000+(1:nTrials);
    [summary,trials] = lab.cartpole.evaluate_cartpole(plans,p.Xref,p.obj_simu,p.dt,process,seeds);
    [sensors,sensorTrials] = lab.cartpole.sensor_trials(plans([1 end-2]),p,seeds);
    log = table((0:numel(history)-1)',[history.samples]',[history.tries]',...
        [history.change]',[history.J]','VariableNames',...
        {'round','observed','fits','policyRMSChange','nominalCost'});
    errors = array2table([history.rmse]','VariableNames',{'p','theta','pdot','tdot'});
    b = struct('summary',summary,'trials',trials,'sensors',sensors,'sensorTrials',sensorTrials,...
        'plans',plans,'history',history,'validation',[log errors]);

    %% One seed for the original six plots and noisy replay
    replay = struct('name',"Open loop",'X',p.Xref,'U',p.Uref,'K',zeros(size(initial.K)));
    b.open = lab.cartpole.trace(replay,p);
    b.ilqr = lab.cartpole.trace(initial,p);
    b.push = lab.cartpole.trace(initial,p,struct('disturbance',true));
    b.ilqg = lab.cartpole.trace(plans(2),p,process);
    b.learned = lab.cartpole.trace(plans(end-2),p,process);
    sensor = process;
    sensor.mnoise = true;
    sensor.sensorStd = 0.02;
    b.raw = lab.cartpole.trace(initial,p,sensor);
    sensor.ekf = true;
    b.ekf = lab.cartpole.trace(initial,p,sensor);
    sensor.sensorStd = process.sensorStd;
    b.demo = lab.cartpole.trace(plans(end-2),p,sensor);
    b.demoNoise = sensor;
    b.replay = struct('Z',b.demo.Z,'processKick',b.demo.kick,'speed',2,'fps',30,...
        'title','GP-iLQG with EKF feedback');
end

function out = policy(name,entry)
    out = struct('name',name,'X',entry.X,'U',entry.U,'K',entry.K);
end
