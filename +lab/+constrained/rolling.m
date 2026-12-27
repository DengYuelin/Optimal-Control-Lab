function run = rolling(p,plan,method,H,wind,count,seed)
    % ROLLING   Identical measurements, wind, cost and window for all solvers.
    % plan is the nominal full-length SQP solution with no wind information.
    if nargin<6, count = 0; end
    if nargin<7, seed = 17; end
    % Reset a local stream per step to pair prefixes across sample budgets.
    n = numel(p.Uref);
    X = zeros(2,n+1);
    X(:,1) = p.x0;
    predicted = p.x0;
    warm = plan.U;
    U = zeros(1,n);
    prep = U;
    fb = U;
    passes = U;
    innovation = X(:,1:n);
    violation = U;
    numValid = U;
    effective = U;
    status = strings(1,n);
    inspect = find(wind~=0,1)+1;
    snapshot = [];
    if isempty(inspect), inspect = 1; end
    for k = 1:n
        % Prepare using the nominal prediction, never the realized gust.
        timer = tic;
        idx = k:min(n,k+H-1);
        w = p;
        w.Xref = p.Xref(:,[idx idx(end)+1]);
        w.Uref = p.Uref(idx);
        if idx(end)<n, w.Qf = 5*p.Q; end
        initial = warm(idx);
        if method=="RTI"
            w.x0 = predicted;
            q = lab.constrained.prepare(w,initial);
        end
        prep(k) = 1000*toc(timer);
        % The measurement first becomes available here.
        timer = tic;
        w.x0 = X(:,k);
        innovation(:,k) = w.x0-predicted;
        switch method
            case "RTI"
                qp = lab.constrained.feedback(q,w.x0);
                passes(k) = 1;
                seq = min(p.limit,max(-p.limit,qp.U));
                status(k) = "one QP";
                if ~qp.ok
                    seq = initial;
                    status(k) = "local QP unresolved";
                end
            case "SQP"
                solved = lab.constrained.sqp(w,initial,12);
                passes(k) = height(solved.history);
                seq = solved.U;
                status(k) = solved.stop;
            case "MPPI"
                stream = RandStream('mt19937ar','Seed',seed+10000*k);
                draw = lab.constrained.mppi(w,initial,count,stream);
                numValid(k) = sum(draw.valid);
                if numValid(k)>0, effective(k) = 1/sum(draw.weights.^2); end
                passes(k) = count;
                seq = draw.U;
                status(k) = draw.fallback;
            otherwise
                error('lab:Method','Choose SQP, RTI or MPPI.')
        end
        U(k) = seq(1);
        fb(k) = 1000*toc(timer);
        % Diagnostic rollouts are outside both measured computation phases.
        test = lab.constrained.rollout(w,seq);
        violation(k) = max(0,max(abs(test.error(2:end)))-p.width);
        if k==inspect
            snapshot = struct('k',k,'x0',w.x0,'predicted',predicted,...
                'initial',initial,'trial',test,'t',p.tseq([idx idx(end)+1]),...
                'problem',w);
            if method=="MPPI", snapshot.draw = draw; end
        end
        warm(idx) = seq;          % next window reuses its overlapping tail
        predicted = test.X(:,2);  % wind-free prediction at the next instant
        X(:,k+1) = p.step(X(:,k),U(k)+wind(k));
    end
    run = lab.constrained.rollout(p,U,wind);
    run.method = method;
    run.count = count;
    run.seed = seed;
    run.prep = prep;
    run.feedback = fb;
    run.passes = passes;
    run.innovation = innovation;
    run.predictedViolation = violation;
    run.status = status;
    run.numValid = numValid;
    run.effective = effective;
    run.snapshot = snapshot;
end
