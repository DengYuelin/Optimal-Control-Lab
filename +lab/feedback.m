function policy = feedback(name,K,opts)
    % FEEDBACK   Turn a designed gain into a controller for execute_policy.
    % K is stationary or one page per command. Use the same K to isolate
    % feedback information (state, raw measurement or Kalman estimate).
    if nargin < 3, opts = struct; end
    if ~isfield(opts,'source'), opts.source = "state"; end
    if ~isfield(opts,'feedforward'), opts.feedforward = true; end
    if ~isfield(opts,'integrate'), opts.integrate = []; end
    if ~isfield(opts,'filter'), opts.filter = []; end
    policy.name = string(name);
    policy.source = string(opts.source);
    policy.filter = opts.filter;
    policy.K = K;
    policy.feedforward = opts.feedforward;
    % Set integrate = dt*C for the LQI error accumulator.
    policy.integrate = opts.integrate;
    assert(ismember(policy.source,["state","raw","kalman"]),...
        'lab:Feedback','Select state, raw, or kalman feedback.');
    assert(policy.source~="kalman" || ~isempty(policy.filter),...
        'lab:Filter','Kalman feedback needs its own A, B, W and V.');
end
