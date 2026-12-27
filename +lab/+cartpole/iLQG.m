function [Xg,Ug,kseq,Kseq,Total_cost,info] = iLQG(f,XOUT,UOUT,maxiter,opts)
    % iLQG   Plan under state and motor noise, assuming full state feedback.
    % Preserve the original API and reuse the deterministic recursion.
    % The three terms inside "if opts.stochastic" in iLQR.m are exactly
    % the difference between the two backward passes.
    %
    % opts.forceStd = 0 gives constant additive noise and unchanged gains.
    % Total_cost scores the nominal rollout. info.localValue includes
    % the quadratic approximation to future noise and policy corrections.
    % For actual expected performance, average executed trajectories.
    if nargin < 5, opts = struct; end
    opts.stochastic = true;
    [Xg,Ug,kseq,Kseq,Total_cost,info] = lab.cartpole.iLQR(f,XOUT,UOUT,maxiter,opts);
end
