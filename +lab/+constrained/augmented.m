function run = augmented(p,rho,nOuter)
    % AUGMENTED   Box iLQR with a projected AL term on both corridor walls.
    % rho=0 gives box control alone. nOuter=1 gives a fixed penalty only.
    U = p.Uref;
    lambda = zeros(2,numel(U)+1);
    trace = zeros(nOuter,5);
    for j = 1:nOuter
        [run,passes] = improve(p,U,lambda,rho);
        U = run.U;
        lambda = max(0,lambda+rho*walls(p,run));
        trace(j,:) = [rho passes run.J run.violation max(lambda,[],'all')];
        if run.violation<1e-6 && max(abs(lambda.*walls(p,run)),[],'all')<1e-4
            break
        end
        rho = 2*rho;
    end
    run.history = array2table(trace(1:j,:),'VariableNames',...
        {'rho','passes','J','violation','peakMultiplier'});
    run.lambda = lambda;
end

function [run,passes] = improve(p,U,lambda,rho)
    run = lab.constrained.rollout(p,U);
    for passes = 1:40
        [d,K] = backward(p,run,lambda,rho);
        if max(abs(d))<1e-7, break; end
        base = merit(p,run,lambda,rho);
        accepted = false;
        for alpha = 2.^(0:-1:-10)
            x = p.x0;
            for k = 1:numel(U)
                request = run.U(k)+alpha*d(k)+K(k,:)*(x-run.X(:,k));
                U(k) = min(p.limit,max(-p.limit,request));
                x = p.step(x,U(k));
            end
            next = lab.constrained.rollout(p,U);
            if merit(p,next,lambda,rho)<base
                run = next;
                accepted = true;
                break
            end
        end
        if ~accepted, break; end
    end
end

function c = walls(p,r)
    c = [r.error;-r.error]-p.width;
end

function value = merit(p,r,lambda,rho)
    value = r.J;
    if rho>0
        active = max(0,lambda+rho*walls(p,r));
        value = value+sum(active.^2-lambda.^2,'all')/(2*rho);
    end
end

function [d,K] = backward(p,r,lambda,rho)
    % Each wall is affine, so only the position gradient and curvature
    % change. Ignore second derivatives of the transition as in lesson 1.7.
    n = numel(r.U);
    % Both the feedforward direction and K carry their signs (lesson 1.7).
    d = zeros(1,n);
    K = zeros(n,2);
    w = max(0,lambda+rho*walls(p,r));
    g = w(1,:)-w(2,:);
    curvature = rho*sum(w>0,1);
    e = r.X-p.Xref;
    grad = p.Qf*e(:,end)+[g(end);0];
    P = p.Qf+diag([curvature(end) 0]);
    for k = n:-1:1
        [~,A,B] = p.step(r.X(:,k),r.U(k));
        F = [A B];
        q = [p.Q*e(:,k)+[g(k);0];p.R*r.U(k)]+F'*grad;
        Qzz = blkdiag(p.Q,p.R)+F'*P*F;
        Qzz(1,1) = Qzz(1,1)+curvature(k);
        % This scalar box subproblem has either a free solution or a bound.
        u = r.U(k)-q(3)/Qzz(3,3);
        d(k) = min(p.limit,max(-p.limit,u))-r.U(k);
        if abs(u)<p.limit
            K(k,:) = -Qzz(3,1:2)/Qzz(3,3);
        end
        grad = q(1:2)+Qzz(1:2,3)*d(k);
        P = Qzz(1:2,1:2)+Qzz(1:2,3)*K(k,:);
        P = (P+P')/2;
    end
end
