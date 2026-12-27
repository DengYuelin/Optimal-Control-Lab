function r = pendulum_energy(dt)
    % PENDULUM_ENERGY   Free motion from rest, in radians and seconds.
    % All four discrete maps take one step per sample with zero torque.
    if nargin < 1, dt = 0.05; end
    % Resolve even the first half-cycle and keep the midpoint root unique.
    validateattributes(dt,{'double'},{'scalar','real','finite','positive','<=',0.5});
    obj = lab.systems.pendulum(1,1,dt);
    t = 0:dt:20;
    x0 = [1;0];
    a = obj.g/obj.l;
    f = @(x) [x(2); -a*sin(x(1))];
    method = ["Explicit Euler";"Semi-implicit Euler";"RK4";"Implicit midpoint"];
    X = zeros(2,numel(t),4);
    X(:,1,:) = repmat(x0,1,1,4);
    for k = 1:numel(t)-1
        x = X(:,k,1);
        X(:,k+1,1) = x + dt*f(x);
        X(:,k+1,2) = obj.step(X(:,k,2),0);
        X(:,k+1,3) = rk4(X(:,k,3),dt,f);
        X(:,k+1,4) = midpoint(X(:,k,4),dt,a);
    end

    %% Exact finite-amplitude motion. The elliptic functions use kappa^2.
    kappa = sin(x0(1)/2);
    K = ellipke(kappa^2);
    [sn,cn] = ellipj(K-sqrt(a)*t,kappa^2);
    r.reference = [2*asin(kappa*sn); -2*kappa*sqrt(a)*cn];
    r.period = 4*K/sqrt(a);
    r.crossingTime = r.period/4:r.period:t(end);

    %% A physical pendulum below the upright energy cannot go over the top.
    r.dt = dt;
    r.t = t;
    r.X = X;
    theta = squeeze(X(1,:,:)).';
    omega = squeeze(X(2,:,:)).';
    mgl = obj.m*obj.g*obj.l;
    r.energy = 0.5*obj.I*omega.^2 + mgl*(1-cos(theta));
    r.barrier = 2*mgl;
    r.relativeError = (r.energy-r.energy(:,1))./r.energy(:,1);
    peakRelativeError = max(abs(r.relativeError),[],2);
    finalRelativeError = r.relativeError(:,end);

    %% Match the nth downward zero crossing to the nth exact crossing.
    % No wrapping: a rotation is not an oscillation. A positive lag is late.
    r.phaseLag = nan(4,numel(r.crossingTime));
    meanPeriod = nan(4,1);
    barrierTime = nan(4,1);
    firstRotation = nan(4,1);
    for i = 1:4
        stop = find(r.energy(i,:)>=r.barrier,1);
        if isempty(stop)
            stop = numel(t)+1;
        else
            barrierTime(i) = t(stop);
        end
        top = find(abs(theta(i,:))>=pi,1);
        if ~isempty(top), firstRotation(i) = t(top); end
        times = downward_crossings(t(1:stop-1),X(:,1:stop-1,i),dt);
        n = min(numel(times),numel(r.crossingTime));
        if n==0, continue; end
        r.phaseLag(i,1:n) = times(1:n)-r.crossingTime(1:n);
        if n>=2, meanPeriod(i) = mean(diff(times(1:n))); end
    end
    periodError = meanPeriod-r.period;
    r.summary = table(method,peakRelativeError,finalRelativeError,meanPeriod,...
        periodError,barrierTime,firstRotation);
end

function next = rk4(x,h,f)
    k1 = f(x);
    k2 = f(x+h*k1/2);
    k3 = f(x+h*k2/2);
    k4 = f(x+h*k3);
    next = x + h*(k1+2*k2+2*k3+k4)/6;
end

function next = midpoint(x,h,a)
    % Eliminate the midpoint speed and solve for the midpoint angle q.
    predictor = x(1)+h*x(2)/2;
    c = h^2*a/4;
    q = predictor;
    for iter = 1:12
        residual = q-predictor+c*sin(q);
        if abs(residual)<1e-13
            v = x(2)-h*a*sin(q);
            next = [x(1)+h*(x(2)+v)/2; v];
            return
        end
        q = q-residual/(1+c*cos(q));
    end
    error('lab:MidpointConvergence','Midpoint solve failed. Reduce the sample time.')
end

function times = downward_crossings(t,X,h)
    % Cubic Hermite interpolation avoids rounding crossing times to samples.
    idx = find(X(1,1:end-1)>0 & X(1,2:end)<=0);
    times = zeros(1,numel(idx));
    for j = 1:numel(idx)
        k = idx(j);
        angle = @(s) (1+2*s)*(1-s)^2*X(1,k) + s*(1-s)^2*h*X(2,k) ...
            + s^2*(3-2*s)*X(1,k+1) + s^2*(s-1)*h*X(2,k+1);
        times(j) = t(k)+h*fzero(angle,[0 1]);
    end
end
