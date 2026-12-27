function q = prepare(p,U)
    % PREPARE   Condense a linearization BEFORE the new measurement.
    % Rows 2*k-1:2*k map the initial perturbation and control stack to dx_(k+1).
    % q.H is the QP Hessian. The number of control intervals is numel(U).
    n = numel(U);
    r = lab.constrained.rollout(p,U);
    S = zeros(2*n,n);
    T = zeros(2*n,2);
    G = zeros(2,n);
    L = eye(2);
    for k = 1:n
        [~,A,B] = p.step(r.X(:,k),U(k));
        G = A*G;
        G(:,k) = B;
        L = A*L;
        rows = 2*k-1:2*k;
        S(rows,:) = G;
        T(rows,:) = L;
    end
    % The initial cost is constant. Only X(:,2:end) depends on the decision.
    D = [repmat(diag(p.Q),n-1,1);diag(p.Qf)];
    e = r.X(:,2:end)-p.Xref(:,2:end);
    q.H = S'*(D.*S)+p.R*eye(n);
    q.f = S'*(D.*e(:))+p.R*U';
    q.df = S'*(D.*T);
    Y = S(1:2:end,:);
    E = T(1:2:end,:);
    q.C = [Y;-Y;eye(n);-eye(n)];
    q.b = [p.width-e(1,:)'; p.width+e(1,:)'; p.limit-U'; p.limit+U'];
    q.db = [-E;E;zeros(2*n,2)];
    q.S = S;
    q.T = T;
    q.nominal = r;
end
