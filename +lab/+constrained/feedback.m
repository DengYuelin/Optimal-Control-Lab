function out = feedback(q,measured)
    % FEEDBACK   Insert the measurement into the condensed QP, then solve.
    % The first state of the window is the measured state of the current tick.
    dx = measured-q.nominal.X(:,1);
    f = q.f+q.df*dx;
    b = q.b+q.db*dx;
    [du,lambda,ok] = dual_qp(q.H,f,q.C,b);
    out.ok = ok;
    out.du = du;
    out.lambda = lambda;
    out.U = q.nominal.U+du';
    delta = reshape(q.S*du+q.T*dx,2,[]);
    out.localX = [measured q.nominal.X(:,2:end)+delta];
    out.stationarity = norm(q.H*du+f+q.C'*lambda,inf);
    out.primal = max(0,max(q.C*du-b));
    out.complementarity = norm(lambda.*(q.C*du-b),inf);
end

function [x,z,ok] = dual_qp(H,f,C,b)
    % min 0.5*x'*H*x+f'*x subject to C*x<=b. H is positive definite.
    % Eliminate x=-H\(f+C'*z). Maximize the concave dual over z>=0 by
    % adding the most violated row and dropping multipliers that reach 0.
    W = H\[-f C'];
    free = W(:,1);
    D = W(:,2:end);
    z = zeros(size(b));
    active = false(size(b));
    x = free;
    ok = false;
    for iter = 1:4*numel(b)
        [violation,i] = max(C*x-b);
        if violation<1e-9
            ok = true;
            return
        end
        if active(i), return; end
        active(i) = true;
        while true
            M = C(active,:)*D(:,active);
            if rcond(M)<1e-13, return; end
            next = zeros(size(b));
            next(active) = M\(C(active,:)*free-b(active));
            neg = next<0;
            if ~any(neg)
                z = next;
                break
            end
            alpha = min(z(neg)./(z(neg)-next(neg)));
            z = z+alpha*(next-z);
            active(neg & z<1e-12) = false;
            z(~active) = 0;
        end
        x = free-D*z;
    end
    % A singular active set or an iteration limit is NOT an infeasibility
    % proof. Leave ok=false so callers can explicitly log a failed local QP.
end
