function [summary,trials] = evaluate_cartpole(plans,Xref,obj_simu,dt,opts,seeds)
    % EVALUATE_CARTPOLE   Each policy sees the same noise for a given seed.
    % Process, sensor and hidden length are applied in the plant only.
    % Do not pool different state-information assumptions in one ranking.
    previousRng = rng;
    restore = onCleanup(@() rng(previousRng));
    N = size(Xref,2);
    m = numel(plans);
    trials = table('Size',[m*numel(seeds),7],...
        'VariableTypes',{'string','double','logical','double','double','double','double'},...
        'VariableNames',{'policy','seed','finite','J','angleError','rmsU','peakU'});
    for j = 1:m
        for i = 1:numel(seeds)
            rng(seeds(i),'twister');
            [X,U] = lab.cartpole.execute_policy(plans(j).X,plans(j).U,plans(j).K,obj_simu,dt,opts);
            J = lab.cartpole.getCost(X,U,100*eye(4),1,N,Xref);
            metrics = [J,abs(X(2,N)-pi),sqrt(mean(U.^2)),max(abs(U))];
            if ~all(isfinite(metrics)), metrics(:) = NaN; end
            row = (j-1)*numel(seeds)+i;
            trials(row,:) = {string(plans(j).name),seeds(i),isfinite(J),...
                metrics(1),metrics(2),metrics(3),metrics(4)};
        end
    end
    % A failed trial remains in the CSV. A mean is left undefined if ANY
    % trial in that group failed, rather than silently changing its size.
    summary = table(string({plans.name})','VariableNames',{'policy'});
    summary.failed = sum(~reshape(trials.finite,[],m),1)';
    summary.meanJ = mean(reshape(trials.J,[],m),1)';
    summary.stdJ = std(reshape(trials.J,[],m),0,1)';
    summary.meanAngleError = mean(reshape(trials.angleError,[],m),1)';
    summary.meanRMS = mean(reshape(trials.rmsU,[],m),1)';
    summary.meanPeak = mean(reshape(trials.peakU,[],m),1)';
end
