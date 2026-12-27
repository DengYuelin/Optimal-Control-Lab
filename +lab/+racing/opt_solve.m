function [U,info,K,X] = opt_solve(route,x,U,options)
    % OPT_SOLVE   Box-constrained iLQR/iLQG prototype for lessons 2.7–2.8 and 2.13–2.16.
    % [U,info,K,X] = lab.racing.opt_solve(route,x,U0,options)
    % route columns [s x y psi kappa left right eyRef epsiRef vRef wheelRef].
    % x is [s ey epsi vx wheel]. U is H-by-2 [steeringTarget acceleration].
    % X has N=H+1 rows. X(1,:) is the current state, not the first prediction.
    % Signed feedback: U(k,:)' + K(:,:,k)*(estimate-X(k,:))'. Here d(k,:)
    % stores the feedforward change k_k. Only this change is scaled by alpha.
    % For linear MPC set options.linear=true to take one local model step.
    if nargin<4, options = struct(); end
    c = defaults(options,route);
    validateattributes(x,{'double'},{'real','finite','size',[1 5]})
    validateattributes(U,{'double'},{'2d','real','finite','ncols',2,'nonempty'})
    H = size(U,1);
    reserve = 0;
    if c.robust
        [~,sigma] = lab.racing.opt_step(route,x,U(1,:),c);
        reserve = .10*sigma;
    end
    c.margin = c.margin+reserve;
    U = clip(U);
    X = zeros(H+1,5);
    X(1,:) = x;
    for k = 1:H
        X(k+1,:) = lab.racing.opt_step(route,X(k,:),U(k,:),c);
    end

    info = struct('accepted',0,'before',0,'after',0,'iterations',0,'reserve',reserve);
    for iteration = 1:c.iterations
        [K,d,extra,F] = backward(route,X,U,c);
        base = value(route,X,U,c,extra);
        if iteration==1, info.before = base; end
        info.iterations = iteration;
        info.after = base;
        improved = false;
        for alpha = [1 .5 .25 .125 .0625]
            trial = X;
            candidate = U;
            for k = 1:H
                dx = trial(k,:)-X(k,:);
                u = clip(U(k,:)+alpha*d(k,:)+dx*K(:,:,k)');
                candidate(k,:) = u;
                if c.linear
                    trial(k+1,:) = X(k+1,:)+[dx u-U(k,:)]*F(:,:,k)';
                else
                    trial(k+1,:) = lab.racing.opt_step(route,trial(k,:),u,c);
                end
            end
            next = value(route,trial,candidate,c,extra);
            if next<base-1e-9
                U = candidate;
                X = trial;
                info.accepted = info.accepted+1;
                info.after = next;
                improved = true;
                break
            end
        end
        if c.linear || ~improved, break; end
    end
    r = lab.racing.opt_at(route,X(:,1),c.loop);
    info.violation = max([0;X(:,2)-r(:,6)+c.margin;-X(:,2)-r(:,7)+c.margin]);
    if nargout>=3
        % Feedback is linearized around the accepted trajectory.
        K = backward(route,X,U,c);
    end
end

function c = defaults(options,route)
    c = struct('iterations',3,'mu',.75,'margin',.18,'noise',0,'contour',false,...
        'free_line',false,'robust',false,'linear',false,'loop',false,...
        'basis',[],'inv',[],'memory',[]);
    for name = string(fieldnames(options))'
        assert(isfield(c,name),'Unknown option %s.',name)
        c.(name) = options.(name);
    end
    validateattributes(c.iterations,{'numeric'},{'scalar','integer','positive','finite'})
    validateattributes(c.noise,{'double'},{'real','nonnegative','finite','scalar'})
    validateattributes(c.mu,{'double'},{'real','positive','finite','scalar'})
    validateattributes(c.margin,{'double'},{'real','nonnegative','finite','scalar'})
    validateattributes(route,{'double'},{'2d','real','finite','ncols',11})
    assert(size(route,1)>=3 && all(diff(route(:,1))>0) && all(route(:,[6 7 10])>0,'all') ...
        && all(vecnorm(diff(route(:,2:3)),2,2)>=1e-7),'Invalid race route.')
    if c.loop
        assert(abs(route(1,1))<1e-8 && norm(route(end,2:3)-route(1,2:3))<=1e-6,...
            'Periodic tables include a closing endpoint.')
    end
    c.length = route(end,1)-route(1,1);
    n = size(c.basis,1);
    if n>0
        validateattributes(c.basis,{'double'},{'2d','real','finite','ncols',5})
        assert(n<=64,'Maximum dictionary size is 64.')
    end
    if ~isempty(c.inv)
        validateattributes(c.inv,{'double'},{'real','finite','size',[n n]})
    end
    if ~isempty(c.memory)
        validateattributes(c.memory,{'double'},{'2d','real','finite','ncols',6})
        assert(size(c.memory,1)>=3 && all(diff(c.memory(:,1))>0) && ...
            all(diff(c.memory(:,6))<=0) && c.memory(end,6)>=0 && c.memory(1,6)>0,...
            'Expected a successful lap with non-increasing time to go.')
    end
end

function u = clip(u)
    u = min([.434 6],max([-.466 -6],u));
end

function [K,d,extra,F] = backward(route,X,U,c)
    H = size(U,1);
    [F,g,C] = derivatives(route,X,U,c);
    [~,gv,Hp] = terminal(X(end,:),c);
    p = g(1:5,end)+gv;
    P = C(1:5,1:5,end)+Hp;
    K = zeros(2,5,H);
    d = zeros(H,2);
    extra = zeros(H,2);
    for k = H:-1:1
        % Expected quadratic cost of independent control-dependent noise.
        % Freeze this extra curvature for all trials of the same line search.
        M = F(:,:,k)'*P*F(:,:,k);
        w = c.noise^2*max(0,diag(M(6:7,6:7)));
        extra(k,:) = w';
        qk = g(:,k)+F(:,:,k)'*p;
        qk(6:7) = qk(6:7)+w.*U(k,:)';
        Qk = C(:,:,k)+M;
        Qk(6:7,6:7) = Qk(6:7,6:7)+diag(w+1e-4);
        [d(k,:),K(:,:,k)] = boxQP(qk,Qk,U(k,:));
        p = qk(1:5)+Qk(1:5,6:7)*d(k,:)';
        P = Qk(1:5,1:5)+Qk(1:5,6:7)*K(:,:,k);
        P = (P+P')/2;
    end
end

function [F,g,C] = derivatives(route,X,U,c)
    % Central differences for the transition and residual Jacobians.
    % Stack the whole trajectory to avoid one call per time and coordinate.
    n = size(X,1);
    fdStep = 1e-5;
    z = [X [U;0 0]];
    terminalRow = (1:n)'==n;
    E = residual(route,z,c,terminalRow);
    F = zeros(5,7,n-1);
    J = zeros(10,7,n);
    for j = 1:7
        a = z; b = z;
        a(:,j) = a(:,j)+fdStep;
        b(:,j) = b(:,j)-fdStep;
        delta = residual(route,a,c,terminalRow)-residual(route,b,c,terminalRow);
        J(:,j,:) = reshape(delta'/(2*fdStep),10,1,n);
        plus = lab.racing.opt_step(route,a(1:end-1,1:5),a(1:end-1,6:7),c);
        minus = lab.racing.opt_step(route,b(1:end-1,1:5),b(1:end-1,6:7),c);
        F(:,j,:) = reshape((plus-minus)'/(2*fdStep),5,1,n-1);
    end
    % Gauss-Newton approximation for 1/2 ||residual||^2.
    g = reshape(pagemtimes(J,'transpose',reshape(E',10,1,n),'none'),7,n);
    C = pagemtimes(J,'transpose',J,'none');
end

function [d,K] = boxQP(qk,Qk,u)
    % Solve the two-dimensional box QP by comparing the interior point
    % with the minimum on each edge. Saturated rows have zero feedback.
    G = Qk(6:7,6:7);
    a = G(1,1); b = G(1,2); c = G(2,2);
    D = a*c-b*b;
    assert(D>1e-14,'Non-positive control Hessian.')
    lo = [-.466 -6]-u;
    hi = [.434 6]-u;
    g = qk(6:7);
    x = [lo(1);hi(1)];
    y = [lo(2);hi(2)];
    candidates = [(b*g(2)-c*g(1))/D (b*g(1)-a*g(2))/D;...
        x min(hi(2),max(lo(2),-(g(2)+b*x)/c));...
        min(hi(1),max(lo(1),-(g(1)+b*y)/a)) y];
    valid = all(candidates>=lo & candidates<=hi,2);
    candidates = candidates(valid,:);
    [~,best] = min(.5*sum((candidates*G).*candidates,2)+candidates*g);
    d = candidates(best,:);
    free = d>lo & d<hi;
    K = zeros(2,5);
    if any(free)
        Qux = Qk(6:7,1:5);
        K(free,:) = -G(free,free)\Qux(free,:);
    end
end

function cost = value(route,X,U,c,extra)
    final = (1:size(X,1))'==size(X,1);
    e = residual(route,[X [U;0 0]],c,final);
    cost = terminal(X(end,:),c)+.5*(sum(e.^2,'all')+sum(extra.*U.^2,'all'));
end

function e = residual(route,z,c,final)
    r = lab.racing.opt_at(route,z(:,1),c.loop);
    y = z(:,2); v = z(:,4); wheel = z(:,5);
    steer = z(:,6); accel = z(:,7);
    active = ~final;
    lateral = v.^2.*tan(wheel)/.256;
    wall = max(0,max(y-r(:,6),-y-r(:,7))+c.margin);
    grip = max(0,hypot(lateral,active.*accel)-.88*c.mu*9.81);
    if c.free_line
        ey = y; epsi = z(:,3); ref = atan(.256*r(:,5));
        wy = 1.9; wh = 2.1; corridor = .49;
    else
        ey = y-r(:,8); epsi = z(:,3)-r(:,9); ref = r(:,11);
        wy = 12; wh = 4; corridor = .07;
    end
    if c.contour
        speed = 2*max(0,v-3.65);
        offset = 10*max(0,abs(ey)-corridor);
    else
        speed = 1.55*(v-r(:,10));
        offset = zeros(size(v));
    end
    f = 1+final;
    e = [f.*wy.*ey f.*wh.*epsi f.*speed f.*1.2.*(wheel-ref) ...
         active.*1.15.*(steer-ref) active.*.17.*accel active.*2.*(steer-wheel) ...
         95*wall .90*grip offset];
end

function [cost,g,P] = terminal(x,c)
    cost = 0;
    g = zeros(5,1);
    P = zeros(5);
    if ~c.contour, return; end
    if isempty(c.memory)
        cost = -24*x(1);
        g(1) = -24;
        return
    end
    % Interpolate remaining time and penalize excess terminal distance
    % from a completed lap. This is a soft tube, not a hard safety proof.
    z = history(x(1),c);
    slope = (history(x(1)+1e-4,c)-z)/1e-4;
    scale = 24*c.length/c.memory(1,6);
    cost = scale*z(6);
    g(1) = scale*slope(6);
    tube = [.08 .06 .25 .06];
    weights = [220 65 9 30];
    err = x(2:5)-z(2:5);
    slack = err-min(tube,max(-tube,err));
    for j = find(slack~=0)
        a = zeros(5,1);
        a(1) = -slope(j+1);
        a(j+1) = 1;
        cost = cost+.5*weights(j)*slack(j)^2;
        g = g+weights(j)*slack(j)*a;
        P = P+weights(j)*(a*a');
    end
end

function z = history(progress,c)
    lap = floor(progress/c.length);
    s = progress-c.length*lap;
    j = find(c.memory(:,1)<=s,1,'last');
    if isempty(j), j = 1; end
    j = min(j,size(c.memory,1)-1);
    a = c.memory(j,:);
    delta = c.memory(j+1,:)-a;
    z = a+min(1,max(0,(s-a(1))/delta(1)))*delta;
    z(6) = z(6)-c.memory(1,6)*lap;
end
