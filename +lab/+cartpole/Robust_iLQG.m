function [Xg,Ug,kseq,Kseq,Total_cost,info] = Robust_iLQG(XOUT,UOUT,maxiter,Epsilon,opts)
    % Robust_iLQG   Inner planning loop for a fixed GP discrepancy model.
    % Epsilon is the output of train_GP. Pass [] for the initial iLQG
    % policy before any model errors have been observed.
    % Set opts.useVariance=false to isolate the change from the mean.
    if nargin < 4, Epsilon = []; end
    if nargin < 5, opts = struct; end
    opts.GP = Epsilon;
    [Xg,Ug,kseq,Kseq,Total_cost,info] = lab.cartpole.iLQG(@lab.cartpole.cartpole_ct,XOUT,UOUT,maxiter,opts);
end
