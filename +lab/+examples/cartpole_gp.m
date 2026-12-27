function r = cartpole_gp(nTrials)
    % CARTPOLE_GP   Separate mean correction, GP uncertainty and motor noise.
    % r = lab.examples.cartpole_gp(); disp(r.summary); disp(r.validation)
    if nargin < 1, nTrials = 20; end
    validateattributes(nTrials,{'double'},{'scalar','integer','positive','finite'})

    %% Use the same reference as 1.8. The pole length is already calibrated.
    p = lab.cartpole.reference();
    model = p.obj_simu;
    model.l = 1.3;
    p.obj_simu = model;
    planning = lab.cartpole.calibration(model,p.dt);
    execution = planning;                   % one known motor channel for all
    execution.plant = lab.cartpole.test_plant();
    execution.plant.mc = 1.2;               % extra cart mass hidden from planner
    planning.model = model;
    planning.stochastic = true;

    %% One full-state training rollout. Model labels include execution noise.
    seedPlan = lab.cartpole.design_policy("Training",p,planning);
    training = lab.cartpole.trace(seedPlan,p,execution,748);
    [S,Y] = lab.cartpole.collect_residuals(training.X,training.U,model,p.dt);
    stream = RandStream('mt19937ar','Seed',748);
    trainIndices = randperm(stream,size(S,2),300);
    GP = lab.cartpole.train_GP(S(:,trainIndices),Y(:,trainIndices),struct('noiseRatio',0.8));

    %% Start every replan from the very same trajectory and feedback gains.
    % The covariance depends on the kernel and Cholesky factor, not weights.
    % Zero weights disable both mu and its Jacobian while retaining sigma.
    planning.seed = seedPlan;
    plans = lab.cartpole.design_policy("iLQG",p,planning);
    planning.GP = GP;
    planning.useVariance = false;
    plans(2) = lab.cartpole.design_policy("Mean only",p,planning);
    planning.useVariance = true;
    planning.GP.weights(:) = 0;
    plans(3) = lab.cartpole.design_policy("Variance only",p,planning);
    planning.GP = GP;
    plans(4) = lab.cartpole.design_policy("Mean + variance",p,planning);

    %% Executions see the physical noise law only. No extra GP draw is added.
    seeds = 9000+(1:nTrials);
    [r.summary,r.trials] = lab.cartpole.evaluate_cartpole(plans,p.Xref,model,p.dt,execution,seeds);
    r.runs = arrayfun(@(a) lab.cartpole.trace(a,p,execution,seeds(1)),plans);
    r.model = model;
    r.plant = execution.plant;
    r.tseq = p.tseq;
    r.Xref = p.Xref;
    r.training = training;
    r.seedPlan = seedPlan;
    r.trainIndices = trainIndices;
    r.GP = GP;
    r.plans = plans;

    %% Audit conditional means on a separate rollout. Never fit to its labels.
    refitted = model;
    refitted.l = lab.cartpole.fit_length(training.X,training.U,model,p.dt);
    r.refitLength = refitted.l;
    held = lab.cartpole.trace(seedPlan,p,execution,749);
    queries = [held.X(:,1:end-1);held.U];
    actual = transitions(queries,r.plant,p.dt);
    residual = actual - transitions(queries,model,p.dt);
    [mu,sigma] = lab.cartpole.predict_GP(GP,queries);
    rmse = @(e) sqrt(mean(e.^2,2));
    state = ["p";"theta";"v";"omega"];
    nominalRMSE = rmse(residual);
    refittedRMSE = rmse(actual-transitions(queries,refitted,p.dt));
    gpRMSE = rmse(residual-mu);
    meanSigma = mean(sigma,2);
    r.validation = table(state,nominalRMSE,refittedRMSE,gpRMSE,meanSigma);

    %% Change only the angle in an independent grid of one-step tests.
    theta = linspace(-pi,2*pi,181)';
    queries = zeros(5,numel(theta));
    queries(2,:) = theta';
    queries(5,:) = 2;                       % 2 N, cart and pole at rest
    residual = transitions(queries,r.plant,p.dt)-transitions(queries,model,p.dt);
    [mu,sigma] = lab.cartpole.predict_GP(GP,queries);
    truth = residual(3,:)';                  % cart velocity increment in m/s
    mu = mu(3,:)';
    sigma = sigma(3,:)';
    absError = abs(truth-mu);
    r.probe = table(theta,truth,mu,sigma,absError);
end

function Y = transitions(S,obj,dt)
    % Simulator-only scoring: use identical query states, no sampled noise.
    Y = zeros(4,size(S,2));
    for k = 1:size(S,2)
        Y(:,k) = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,...
            S(1:4,k),S(5,k),obj,dt);
    end
end
