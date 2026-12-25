function plan = trajectory(p,U0,method,maxiter)
    % TRAJECTORY   Find a feasible single-input trajectory by iLQR or DDP.
    % p.step returns [xnext,A,B] and for DDP also D2(:,:,i) = Hessian of
    % xnext(i) in [x;u]. The objective is lab.getCost(X,U,p).
    % Follow the original cart-pole convention here. Both gains are SIGNED.
    % u_new = u + alpha*kseq + Kseq*(x_new-x).
    if nargin < 4, maxiter = 80; end
    validateattributes(maxiter,{'double'},{'scalar','integer','nonnegative','finite'});
    method = string(method);
    assert(isscalar(method) && ismember(method,["iLQR","DDP"]),...
        'lab:Method','Select iLQR or DDP.');
    H = size(p.Uref,2);
    assert(size(p.Uref,1)==1,'lab:Input','The trajectory solver takes one input.');
    validateattributes(U0,{'double'},{'size',[1 H],'finite','real'});

    %% Roll forward from the given initial state. No seed path is needed.
    U = U0;
    X = zeros(numel(p.x0),H+1);
    X(:,1) = p.x0;
    for k = 1:H
        X(:,k+1) = p.step(X(:,k),U(k));
    end
    J = lab.getCost(X,U,p);
    assert(isfinite(J),'lab:Diverged','Initial trajectory diverged.');
    cost = zeros(1,maxiter+1);
    cost(1) = J;
    alpha = zeros(1,maxiter);
    lambdaLog = zeros(1,maxiter);
    accepted = 0;
    attempts = 0;
    lambda = 0;
    stop = "iteration limit";

    for iter = 1:maxiter
        attempts = iter;
        [kseq,Kseq,ok] = backward_pass(p,X,U,method,lambda);
        if ok && max(abs(kseq(:)))<1e-5
            % Damping can hide a large correction. Check the undamped
            % model before declaring convergence, even at roundoff.
            small = lambda==0;
            if ~small
                [plain,~,convex] = backward_pass(p,X,U,method,0);
                small = convex && max(abs(plain(:)))<1e-5;
            end
            if small
                stop = "small update";
                break
            end
        end

        %% Keep the nominal rollout fixed until a trial improves its cost.
        better = false;
        if ok
            for a = 2.^(0:-1:-10)
                [Xnew,Unew] = forward_pass(p,X,U,kseq,Kseq,a);
                Jnew = lab.getCost(Xnew,Unew,p);
                if isfinite(Jnew) && Jnew<J
                    better = true;
                    break
                end
            end
        end
        if better
            X = Xnew;
            U = Unew;
            J = Jnew;
            accepted = accepted+1;
            cost(accepted+1) = J;
            alpha(accepted) = a;
            lambdaLog(accepted) = lambda;
            lambda = lambda/10;
            if lambda<1e-8, lambda = 0; end
        else
            % A nonpositive input Hessian also restarts the entire pass.
            lambda = max(1e-4,10*lambda);
        end
    end

    %% Return gains at the last accepted nominal, even at an iteration cap.
    lambda = 0;
    [kseq,Kseq,ok] = backward_pass(p,X,U,method,lambda);
    while ~ok && lambda<1e12
        lambda = max(1e-4,10*lambda);
        [kseq,Kseq,ok] = backward_pass(p,X,U,method,lambda);
    end
    assert(ok,'lab:BackwardPass','Could not form finite feedback at the returned path.');
    plan.X = X;
    plan.U = U;
    plan.kseq = kseq;
    plan.Kseq = Kseq;
    plan.J = J;
    plan.info.method = method;
    plan.info.cost = cost(1:accepted+1);
    plan.info.alpha = alpha(1:accepted);
    plan.info.lambda = lambdaLog(1:accepted);
    plan.info.finalLambda = lambda;
    plan.info.attempts = attempts;
    plan.info.stop = stop;
end

function [kseq,Kseq,ok] = backward_pass(p,X,U,method,lambda)
    [nx,N] = size(X);
    kseq = zeros(1,1,N-1);
    Kseq = zeros(1,nx,N-1);
    P = p.Qf;
    grad = P*(X(:,N)-p.Xref(:,N));
    C = blkdiag(p.Q,p.R);
    second = method=="DDP";
    ok = false;
    for k = N-1:-1:1
        if second
            [~,A,B,D2] = p.step(X(:,k),U(k));
        else
            [~,A,B] = p.step(X(:,k),U(k));
        end
        L = [A B];
        c = [p.Q*(X(:,k)-p.Xref(:,k)); p.R*(U(k)-p.Uref(k))];
        q = c + L'*grad;
        Q = C + L'*P*L;
        if second
            % The only distinction between the two local quadratic models.
            for i = 1:nx
                Q = Q + grad(i)*D2(:,:,i);
            end
        end
        G = Q(end,end)+lambda;
        if ~isfinite(G) || G<=0, return; end
        kseq(1,1,k) = -q(end)/G;
        Kseq(:,:,k) = -Q(end,1:nx)/G;

        % Eliminate the input from the regularized quadratic.
        grad = q(1:nx) + Q(1:nx,end)*kseq(1,1,k);
        P = Q(1:nx,1:nx) + Q(1:nx,end)*Kseq(:,:,k);
        P = (P+P')/2;
    end
    ok = all(isfinite(kseq),'all') && all(isfinite(Kseq),'all');
end

function [Xnew,Unew] = forward_pass(p,X,U,kseq,Kseq,alpha)
    Xnew = zeros(size(X));
    Unew = zeros(size(U));
    Xnew(:,1) = p.x0;
    for k = 1:numel(U)
        dx = Xnew(:,k)-X(:,k);
        Unew(k) = U(k) + alpha*kseq(1,1,k) + Kseq(:,:,k)*dx;
        Xnew(:,k+1) = p.step(Xnew(:,k),Unew(k));
    end
end
