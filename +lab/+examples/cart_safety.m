function r = cart_safety(rate)
    % CART_SAFETY   Can we still brake after holding this command?
    % p >= 0 is the permitted half-line. Negative velocity heads for p = 0.
    if nargin < 1, rate = 5; end
    validateattributes(rate,{'double'},{'real','scalar','positive','finite'})
    [cart,~,~,K] = lab.examples.cart_setup();
    r.K = K;                    % frozen lesson 1.1 feedback
    r.limit = 3;                % symmetric force limit (N)
    r.rate = rate;              % continuous CBF decay rate (1/s)
    r.x0 = [1;0];
    methods = ["Clipped LQR" "CBF-QP" "Backup"];
    periods = [cart.dt,8*cart.dt];
    for i = 1:numel(periods)
        plant = lab.systems.double_integrator(cart.m,periods(i));
        for j = 1:numel(methods)
            r.runs(i,j) = run(plant,r.x0,K,r.limit,rate,methods(j));
        end
    end

    % Even maximum braking cannot keep this start on the positive side.
    r.tooLate = run(cart,[0.30;-1.5],K,r.limit,rate,"Backup");
    % Two safe-looking sample positions may hide a mid-step crossing.
    probe = lab.systems.double_integrator(cart.m,0.2);
    r.between.time = linspace(0,probe.dt,101);
    r.between.p = 0.01 - 0.3*r.between.time + 0.5*r.limit/cart.m*r.between.time.^2;
    r.between.minP = intervalMin([0.01;-0.3],r.limit,probe);

    runs = reshape(r.runs.',[],1);
    endPosition = arrayfun(@(s) s.X(1,end),runs);
    endVelocity = arrayfun(@(s) s.X(2,end),runs);
    r.summary = table([runs.period]',[runs.method]',[runs.minPosition]',...
        [runs.minMargin]',[runs.interventions]',[runs.lost]',endPosition,endVelocity,...
        'VariableNames',{'dt','filter','minPosition','minMargin','changes',...
        'outside','endPosition','endVelocity'});
end

function z = run(plant,x0,K,limit,rate,method)
    % Separate the proposal from the command actually sent at each step.
    steps = round(4/plant.dt);
    X = zeros(2,steps+1);
    X(:,1) = x0;
    cmd = zeros(1,steps);
    proposed = cmd;
    minP = cmd;
    lower = -limit*ones(1,steps);
    h = zeros(1,steps+1);
    h(1) = margin(x0,limit/plant.m);
    lost = false(1,steps);
    for k = 1:steps
        x = X(:,k);
        proposed(k) = min(limit,max(-limit,-K*x));
        lost(k) = h(k)<-1e-10;
        if method=="CBF-QP"
            if x(2)<0
                % hdot + rate*h >= 0 for the approaching cart.
                lower(k) = max(-limit,limit*(1+rate*h(k)/x(2)));
            end
        elseif method=="Backup"
            % Monotone in u. Choose the smallest force with an available
            % full-brake continuation, checking the whole held interval.
            lower(k) = backupBound(x,plant,limit);
        end
        cmd(k) = max(proposed(k),lower(k));  % scalar Euclidean projection
        if method~="Clipped LQR" && (lost(k) || cmd(k)>limit)
            cmd(k) = limit;                 % emergency action, no guarantee
        end
        X(:,k+1) = plant.step(x,cmd(k));
        h(k+1) = margin(X(:,k+1),limit/plant.m);
        minP(k) = intervalMin(x,cmd(k),plant);
    end
    z = struct('period',plant.dt,'t',(0:steps)*plant.dt,'method',method,'X',X,...
        'proposed',proposed,'U',cmd,'lower',lower,'margin',h,'intervalMin',minP,...
        'minPosition',min(minP),'minMargin',min(h),'lost',any(lost) || h(end)<-1e-10,...
        'interventions',nnz(abs(cmd-proposed)>1e-9));
end

function b = margin(x,a)
    % Signed stopping reserve under immediate full braking.
    b = x(1)-min(x(2),0)^2/(2*a);
end

function p = intervalMin(x,u,plant)
    % Check both endpoints and the interior minimum of the parabola.
    y = plant.step(x,u);
    p = min(x(1),y(1));
    if u>0 && x(2)<0 && y(2)>0
        p = min(p,x(1)-plant.m*x(2)^2/(2*u));
    end
end

function bound = backupBound(x,plant,limit)
    a = limit/plant.m;
    if margin(x,a)<-1e-10
        bound = Inf;                         % no viable continuation
        return
    end
    lo = -limit;
    hi = limit;
    for j = 1:44
        u = (lo+hi)/2;
        after = plant.step(x,u);
        if intervalMin(x,u,plant)>=0 && margin(after,a)>=0
            hi = u;
        else
            lo = u;
        end
    end
    bound = hi;
end
