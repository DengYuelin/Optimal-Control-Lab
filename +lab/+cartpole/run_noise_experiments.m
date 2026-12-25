function [summary,calibration,trials,first,learning,curvesAll] = run_noise_experiments(outputDir,trainingSeeds,testSeeds)
    % RUN_NOISE_EXPERIMENTS   Freeze and score both training procedures.
    % With no destination keep the outputs in memory. Pass a fresh folder
    % as the first argument to archive the fits, paired trials and curves.
    if nargin < 1, outputDir = ''; end
    if nargin < 2, trainingSeeds = 748:757; end
    if nargin < 3, testSeeds = 12001:12020; end
    auditSeeds = 13001:13010;
    validateattributes(trainingSeeds,{'double'},{'row','nonnegative','integer','nonempty'});
    validateattributes(testSeeds,{'double'},{'row','nonnegative','integer','nonempty'});
    allSeeds = [trainingSeeds testSeeds auditSeeds];
    assert(numel(unique(allSeeds))==numel(allSeeds),'Training, audit and test seeds must be disjoint.');
    saveFiles = strlength(string(outputDir))>0;
    if saveFiles && ~isfolder(outputDir), mkdir(outputDir); end
    previous = rng;
    restore = onCleanup(@() rng(previous));
    [obj_simu,dt] = lab.cartpole.nominal_model();
    obj_real = lab.cartpole.test_plant();
    opts = lab.cartpole.calibration(obj_simu,dt);
    n = numel(trainingSeeds);
    summaries = cell(n,1);
    measurements = cell(n,1);
    scores = cell(n,1);
    logs = cell(n,1);
    curves = cell(n,1);

    for j = 1:n
        seed = trainingSeeds(j);
        % The first controller has no access to opts. Its horizon, costs,
        % number of passes and data budget match the original baseline.
        [learned,data,Xref,Uref] = lab.cartpole.run_extension1(seed);
        baseline = opts;
        baseline.seedNumber = seed;
        [~,~,~,~,~,known] = lab.cartpole.GP_iLQG(Xref',Uref,5,4,baseline);
        assert(numel(learned)==5 && numel(known)==5,'Expected four learning rounds in both arms.');

        % Freeze the fits. The two additional final replans differ from
        % Extension 1 ONLY in the physical covariance used for planning.
        last = learned(end);
        model = last.noiseGP;
        previousPlan = policy('seed',learned(end-1));
        constant = model;
        constant.alpha(:) = 0;             % g_j = log of pooled eigenvalue
        pooled = struct('seed',previousPlan,'noiseGP',constant);
        oracle = opts;
        oracle.seed = previousPlan;
        plans = [policy('Known baseline',known(end)),policy('Extension 1',last),...
            replan('Pooled replan',pooled,Xref,Uref,last.GP),...
            replan('Known replan',oracle,Xref,Uref,last.GP)];
        [stats,raw] = lab.cartpole.evaluate_cartpole(plans,Xref,obj_simu,dt,opts,testSeeds);
        summaries{j} = tag(stats,seed);
        measurements{j} = tag(raw,seed);

        % Use the SAME unseen inputs for every covariance model. The
        % baseline's no-data controller is independent of the training seed.
        if j==1
            Scheck = audit_inputs(known(1),obj_simu,dt,opts,auditSeeds);
        end
        [score,curve] = lab.cartpole.score_noise_GP(model,Scheck,obj_real,dt,opts);
        scores{j} = tag(score,seed);
        curves{j} = tag(curve,seed);
        logs{j} = tag(table((0:4)',[learned.samples]',[learned.change]',[known.change]',...
            'VariableNames',{'round','observed','learnedChange','knownChange'}),seed);
        % Save the final estimates and raw training inputs for inspection.
        % Neither the validation nor the audit states are in data.
        if j == 1
            first = struct('known',known,'learned',learned,'data',data,...
                'plans',plans,'Xref',Xref,'Uref',Uref,'curve',curve);
        end
        if saveFiles
            save(fullfile(outputDir,sprintf('fit_%d.mat',seed)),'model','data','plans','Xref','dt');
        end
        fprintf('Training seed %d, mean cost %.2f known and %.2f learned.\n',...
            seed,stats.meanJ(1),stats.meanJ(2))
    end
    summary = vertcat(summaries{:});
    trials = vertcat(measurements{:});
    calibration = vertcat(scores{:});
    learning = vertcat(logs{:});
    curvesAll = vertcat(curves{:});
    if ~saveFiles, return; end
    writetable(summary,fullfile(outputDir,'summary.csv'));
    writetable(trials,fullfile(outputDir,'trials.csv'));
    writetable(calibration,fullfile(outputDir,'calibration.csv'));
    writetable(learning,fullfile(outputDir,'learning.csv'));
    writetable(curvesAll,fullfile(outputDir,'curve.csv'));
    fig = lab.cartpole.plot_noise_learning(curves{1},'off');
    closeFig = onCleanup(@() delete(fig));
    exportgraphics(fig,fullfile(outputDir,'noise.png'),'Resolution',250,'BackgroundColor','white');
end

function S = audit_inputs(initial,obj,dt,opts,seeds)
    N = numel(initial.U);
    S = zeros(5,N*numel(seeds));
    for i = 1:numel(seeds)
        rng(seeds(i),'twister')
        [X,U] = lab.cartpole.execute_policy(initial.X,initial.U,initial.K,obj,dt,opts);
        assert(all(isfinite(X),'all'),'An audit trajectory was incomplete.');
        S(:,(i-1)*N+(1:N)) = [X(:,1:end-1);U];
    end
end

function out = policy(name,entry)
    out = struct('name',name,'X',entry.X,'U',entry.U,'K',entry.K);
end

function out = replan(name,options,Xref,Uref,GP)
    [X,U,~,K] = lab.cartpole.Robust_iLQG(Xref',Uref,5,GP,options);
    out = struct('name',name,'X',X,'U',U,'K',K);
end

function t = tag(t,seed)
    t.trainingSeed = repmat(seed,height(t),1);
    t = movevars(t,'trainingSeed','Before',1);
end
