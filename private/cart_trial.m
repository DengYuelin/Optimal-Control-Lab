function c = cart_trial(c,seed)
    % CART_TRIAL   Keep the problem, policies, trajectories and score together.
    if nargin < 2, seed = 748; end
    [runs,s] = lab.compare(c.problem,c.policies,seed);
    s.endOffset = zeros(height(s),1);
    s.endVelocity = zeros(height(s),1);
    s.velocityEstimateRMSE = zeros(height(s),1);
    for i = 1:numel(runs)
        p = c.problem(min(i,numel(c.problem)));
        e = runs(i).X(:,end)-p.Xref(:,end);
        s.endOffset(i,1) = e(1);
        s.endVelocity(i,1) = runs(i).X(2,end);
        dv = runs(i).Xfbk(2,:)-runs(i).X(2,:);
        s.velocityEstimateRMSE(i,1) = sqrt(mean(dv.^2));
    end
    c.runs = runs;
    c.scores = s;
end
