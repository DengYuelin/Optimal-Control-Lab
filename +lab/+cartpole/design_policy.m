function plan = design_policy(name,p,opts)
    % DESIGN_POLICY   Keep the horizon, reference, cost and budget fixed.
    % Use opts.stochastic = true for iLQG. The model may be an estimate.
    % Add opts.GP for the frozen GP-iLQG solver in lessons 1.11 and 1.12.
    if nargin<3, opts = struct; end
    [X,U,k,K,J,info] = lab.cartpole.iLQR(@lab.cartpole.cartpole_ct,...
        p.Xref',p.Uref,p.maxiter,opts);
    plan = struct('name',name,'X',X,'U',U,'K',K,'k',k,'J',J,'info',info);
end
