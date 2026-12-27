function plan = design_policy(name,p,opts)
    % DESIGN_POLICY   Keep the horizon, reference, cost and budget fixed.
    % Use opts.stochastic = true for iLQG. The model may be an estimate.
    % Add opts.GP for the frozen GP-iLQG solver in lessons 1.11 and 1.12.
    if nargin<3, opts = struct; end
    % Only this historical input is one state per row. The returned
    % states are columns. Fields k and K are signed increments and gains.
    [X,U,kseq,Kseq,J,info] = lab.cartpole.iLQR(@lab.cartpole.cartpole_ct,...
        p.Xref.',p.Uref,p.maxiter,opts);
    plan = struct('name',name,'X',X,'U',U,'K',Kseq,'k',kseq,'J',J,'info',info);
end
