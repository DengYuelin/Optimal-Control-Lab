function out = mppi(p,U,count,stream)
    % MPPI   One exponential tilt of a Gaussian around the shifted sequence.
    % The proposal equals the prior, so there is no importance-ratio term.
    % Both refer to the pre-saturation variable. Score the clipped controls.
    n = numel(U);
    sigma = 0.85;
    temperature = 1.5;
    noise = sigma*randn(stream,n,count);
    candidates = min(p.limit,max(-p.limit,U'+noise));
    Y = zeros(n+1,count);
    x = repmat(p.x0,1,count);
    Y(1,:) = x(1,:);
    J = zeros(1,count);
    for k = 1:n
        e = x-p.Xref(:,k);
        J = J+0.5*(sum(e.*(p.Q*e),1)+p.R*candidates(k,:).^2);
        x = p.step(x,candidates(k,:));
        Y(k+1,:) = x(1,:);
    end
    e = x-p.Xref(:,end);
    J = J+0.5*sum(e.*(p.Qf*e),1);
    % The initial state is measured. Match SQP's future-node constraints.
    violation = max(0,max(abs(Y(2:end,:)-p.Xref(1,2:end)'),[],1)-p.width);
    valid = violation<=1e-6;
    w = zeros(1,count);
    fallback = "none";
    if any(valid)
        w(valid) = exp(-(J(valid)-min(J(valid)))/temperature);
        w = w/sum(w);
        updated = min(p.limit,max(-p.limit,U+w*noise'));
        % The weighted update itself must survive nonlinear replay.
        trial = lab.constrained.rollout(p,updated);
        if any(abs(trial.error(2:end))>p.width+1e-6)
            [~,idx] = max(w);
            updated = candidates(:,idx)';
            fallback = "best feasible draw";
        end
    else
        seed = lab.constrained.rollout(p,U);
        [v,idx] = min(violation);
        if max(abs(seed.error(2:end)))-p.width<=v
            updated = U;
            fallback = "seed";
        else
            updated = candidates(:,idx)';
            fallback = "least violation";
        end
    end
    out = struct('U',updated,'weights',w,'Y',Y,'J',J,'violation',violation,...
        'valid',valid,'noise',noise,'temperature',temperature,'sigma',sigma,...
        'fallback',fallback,'seed',U);
end
