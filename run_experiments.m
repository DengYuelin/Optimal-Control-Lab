function [summary,trials] = run_experiments(seeds,cases)
    % RUN_EXPERIMENTS   Collect paired trials without opening any figures.
    % [summary,trials] = run_experiments(1:100);
    % [c,~] = lab.examples.double_integrator();
    % [summary,trials] = run_experiments(101:120,c(6));
    % Pass your own case struct array with name, problem and policies.
    if nargin < 1, seeds = 1:100; end
    if nargin < 2, cases = lab.examples.double_integrator(); end
    validateattributes(seeds,{'double'},{'vector','integer','nonnegative',...
        'finite','nonempty','<=',2^32-1});
    assert(numel(unique(seeds))==numel(seeds),'lab:Seeds','Use distinct seeds.');
    summaries = cell(numel(cases),1);
    observations = cell(numel(cases),1);
    for j = 1:numel(cases)
        c = cases(j);
        % Repeating a deterministic comparison produces no new evidence.
        noisy = any(arrayfun(@(p) any(p.forceStd) || any(p.sensorStd),c.problem));
        n = 1;
        if noisy, n = numel(seeds); end
        blocks = cell(n,1);
        for i = 1:n
            [~,blocks{i}] = lab.compare(c.problem,c.policies,seeds(i));
        end
        rows = vertcat(blocks{:});
        rows.experiment = repmat(string(c.name),height(rows),1);
        observations{j} = movevars(rows,'experiment','Before',1);
        % Retain policy order within each seed. Each row of cost now
        % corresponds to one policy and each column to one paired seed.
        m = numel(c.policies);
        cost = reshape(rows.J,m,n);
        sd = nan(m,1);
        if n>1, sd = std(cost,0,2); end
        average = @(v) mean(reshape(v,m,n),2);
        summaries{j} = table(rows.experiment(1:m),rows.policy(1:m),...
            repmat(n,m,1),mean(cost,2),sd,average(rows.positionRMSE),...
            average(rows.terminalError),average(rows.rmsForce),average(rows.peakForce),...
            'VariableNames',{'experiment','policy','n','meanJ','stdJ',...
            'meanPositionRMSE','meanTerminalError','meanRmsForce','meanPeakForce'});
    end
    summary = vertcat(summaries{:});
    trials = vertcat(observations{:});
    if nargout==0, disp(summary); end
end
