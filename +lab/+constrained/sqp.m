function run = sqp(p,U,maxSteps)
    % SQP   Gauss-Newton single shooting, full steps on this short task.
    % This particular problem admits full steps. Record nonlinear defects
    % after each trial instead of claiming a general global convergence rule.
    run = lab.constrained.rollout(p,U);
    run.stop = "iteration limit";
    rows = zeros(maxSteps,6);
    first = [];
    passes = 0;
    % For the first sample the reachable y interval is exact for all u.
    lo = p.step(p.x0,-p.limit);
    hi = p.step(p.x0,p.limit);
    reach = [lo(1) hi(1)];
    gate = p.Xref(1,2)+[-1 1]*p.width;
    if reach(2)<gate(1) || reach(1)>gate(2)
        run.stop = "first gate unreachable";
    else
        for k = 1:maxSteps
            q = lab.constrained.prepare(p,U);
            qp = lab.constrained.feedback(q,p.x0);
            if ~qp.ok
                run.stop = "local QP unresolved";
                break
            end
            U = min(p.limit,max(-p.limit,qp.U));
            r = lab.constrained.rollout(p,U);
            if k==1
                first = qp;
                first.actual = r;
            end
            passes = k;
            gap = max(abs(qp.localX(1,:)-r.X(1,:)));
            rows(k,:) = [r.J r.violation gap norm(qp.du,inf) qp.primal qp.stationarity];
            run = r;
            run.stop = "iteration limit";
            if p.drag==0 && r.violation<1e-6
                run.stop = "linear QP solved";
                break
            end
            if norm(qp.du,inf)<1e-5 && r.violation<1e-6
                run.stop = "converged";
                break
            end
        end
    end
    run.first = first;
    run.reach = reach;
    run.gate = gate;
    run.history = array2table(rows(1:passes,:),'VariableNames',...
        {'J','violation','positionGap','maxUpdate','qpViolation','qpStationarity'});
end
