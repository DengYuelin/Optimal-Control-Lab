function [Xg,Ug,kseq,Kseq,GP,history,data] = GP_iLQG(XOUT,UOUT,maxiter,rounds,opts,rollout)
    % GP_iLQG   Lee, Srinivasa and Mason, Algorithm 1 (lessons 1.11 and 1.12).
    %   maxiter counts backward/forward sweeps inside ONE planning problem.
    %   rounds counts physical training rollouts, each followed by a refit.
    %   The default rollout uses the long pole only inside take_real_step.
    %   Use lab.cartpole.run_extension1(748) to start without calibration.
    % history(1) is the no-data baseline. Use .X, .U and .K on the plant.
    % Optional opts.data.S and opts.data.Y reuse transitions from earlier tasks.
    % Extension 1 supplies a SIXTH argument, a plant callback returning
    % only [X,U]. Without it the original known-noise experiment is kept.
    if nargin < 5, opts = struct; end
    learnNoise = nargin >= 6;
    if learnNoise
        assert(isa(rollout,'function_handle'),'Expected a full-state rollout callback.');
        % Keep a small explicit boundary between learning and simulation.
        allowed = {'seedNumber','maxPoints','tolerance','training','dt','data'};
        if ~all(ismember(fieldnames(opts),allowed))
            error('cartpole:learning:PlantOptions',...
                'Extension 1 accepts only learning options. Keep plant settings in the callback.');
        end
        opts.noiseGP = [];            % deterministic bootstrap under unknown noise
    end
    if ~isfield(opts,'seedNumber'), opts.seedNumber = 748; end
    if ~isfield(opts,'maxPoints'), opts.maxPoints = 300; end
    if ~isfield(opts,'tolerance'), opts.tolerance = 1e-3; end
    % Position residuals are often dominated by process noise. After
    % normalizing each state by its residual RMS, allow a substantial
    % observation error instead of interpolating every noisy transition.
    if ~isfield(opts,'training'), opts.training = struct; end
    if ~isfield(opts.training,'noiseRatio'), opts.training.noiseRatio = 0.8; end
    if ~isfield(opts,'pnoise'), opts.pnoise = true; end
    if ~isfield(opts,'disturbance'), opts.disturbance = false; end
    % Perfect state measurements isolate model learning from filtering.
    opts.mnoise = false;
    opts.ekf = false;
    assert(~isfield(opts,'model'),'Learning receives only the nominal simulator.');
    [obj_simu,dt] = lab.cartpole.nominal_model();
    if isfield(opts,'dt'), dt = opts.dt; end
    validateattributes(rounds,{'numeric'},{'integer','nonnegative','scalar'});
    validateattributes(opts.maxPoints,{'numeric'},{'integer','positive','scalar'});
    if ~learnNoise
        rollout = @(X,U,K) lab.cartpole.execute_policy(X,U,K,obj_simu,dt,opts);
    end
    previousRng = rng;
    restore = onCleanup(@() rng(previousRng));
    rng(opts.seedNumber,'twister');

    % 1. An empty learner means zero correction and zero GP uncertainty.
    data = struct('S',zeros(5,0),'Y',zeros(4,0));
    GP = [];
    if isfield(opts,'data') && ~isempty(opts.data.S)
        data = opts.data;
        GP = fit_subset(data,opts);
        if learnNoise
            opts.noiseGP = lab.cartpole.train_noise_GP(data.S,data.Y,obj_simu,dt);
        end
    end
    [Xg,Ug,kseq,Kseq,J,info] = lab.cartpole.Robust_iLQG(XOUT,UOUT,maxiter,GP,opts);
    % A separate initial-policy rollout provides validation transitions.
    % Never append these to data or count them as final evaluation trials.
    [Xv,Uv] = rollout(Xg,Ug,Kseq);
    [Sv,Yv] = lab.cartpole.collect_residuals(Xv,Uv,obj_simu,dt);
    rmse = validation_error(GP,Sv,Yv);
    record = struct('X',Xg,'U',Ug,'K',Kseq,'J',J,'info',info,'rmse',rmse,...
        'samples',size(data.S,2),'change',NaN,'GP',GP,'tries',0);
    if learnNoise, record.noiseGP = opts.noiseGP; end
    history = record;

    for iter = 1:rounds
        % 2. Execute the previous fixed policy and preserve all transitions.
        [Xreal,Ureal] = rollout(Xg,Ug,Kseq);
        [S,Y] = lab.cartpole.collect_residuals(Xreal,Ureal,obj_simu,dt);
        data.S = [data.S S];
        data.Y = [data.Y Y];

        % 3. A small dense GP keeps training inexpensive. As in the paper,
        % retry a worse validation fit, with a finite budget of three draws.
        % Use the best candidate of this round, even if validation worsens.
        best = inf;
        for attempt = 1:3
            candidate = fit_subset(data,opts);
            errorNow = validation_error(candidate,Sv,Yv);
            if norm(errorNow) < best
                GP = candidate;
                rmse = errorNow;
                best = norm(rmse);
            end
            if best <= norm(history(end).rmse), break; end
        end

        if learnNoise
            % Every collected transition contributes to estimating scatter.
            % The independently held-out validation samples never enter it.
            opts.noiseGP = lab.cartpole.train_noise_GP(data.S,data.Y,obj_simu,dt);
        end

        % 4. Keep the reference fixed. Warm start by tracking the old plan
        % with its feedback on the NEW mean model. Then optimize that plan.
        opts.seed = struct('X',Xg,'U',Ug,'K',Kseq);
        [Xg,Ug,kseq,Kseq,J,info] = lab.cartpole.Robust_iLQG(XOUT,UOUT,maxiter,GP,opts);

        % 5. Compare both policies at identical time/state pairs. A change
        % in nominal commands alone would ignore the feedback gains.
        delta = zeros(size(Ug));
        for k = 1:numel(Ug)
            newForce = Ug(k)+Kseq(:,:,k)*(Xreal(:,k)-Xg(:,k));
            delta(k) = newForce-Ureal(k);
        end
        change = sqrt(mean(delta.^2));
        record = struct('X',Xg,'U',Ug,'K',Kseq,'J',J,'info',info,...
            'rmse',rmse,'samples',size(data.S,2),'change',change,'GP',GP,'tries',attempt);
        if learnNoise, record.noiseGP = opts.noiseGP; end
        history(iter+1) = record;
        if change <= opts.tolerance, break; end
    end
end

function GP = fit_subset(data,opts)
    n = size(data.S,2);
    index = randperm(n,min(n,opts.maxPoints));
    GP = lab.cartpole.train_GP(data.S(:,index),data.Y(:,index),opts.training);
end

function rmse = validation_error(GP,S,Y)
    error = Y;
    if ~isempty(GP), error = Y - lab.cartpole.predict_GP(GP,S); end
    rmse = sqrt(mean(error.^2,2));
end
