function [runs,scores] = compare(problem,policies,seed)
    % COMPARE   Drive each policy on its own state with paired noise.
    % Pass one shared problem for controller comparisons. For a controlled
    % change of conditions (e.g. clean vs noisy), pass one per policy.
    if nargin < 3, seed = 1; end
    n = numel(policies);
    assert(n>0 && any(numel(problem)==[1 n]),'lab:Pairing',...
        'Use one shared problem or one problem per policy.');
    names = strings(n,1);
    values = zeros(n,5);
    records = cell(n,1);
    for i = 1:n
        p = problem(min(i,numel(problem)));
        draws = lab.draw_noise(p,seed);
        [X,U,records{i}] = lab.execute_policy(p,policies(i),draws);
        % First state is position here. Evaluate truth and commanded input.
        e = X(1,:)-p.Xref(1,:);
        names(i) = policies(i).name;
        values(i,:) = [records{i}.J sqrt(mean(e.^2)) abs(e(end)) ...
            sqrt(mean(sum(U.^2,1))) max(vecnorm(U,2,1))];
    end
    runs = [records{:}];
    scores = table(names,repmat(seed,n,1),'VariableNames',{'policy','seed'});
    scores = [scores array2table(values,'VariableNames',...
        {'J','positionRMSE','terminalError','rmsForce','peakForce'})];
end
