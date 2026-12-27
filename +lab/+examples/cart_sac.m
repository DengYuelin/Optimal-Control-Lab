function r = cart_sac(seed)
    % CART_SAC   Small soft actor-critic with linear mean, Gaussian exploration
    % and two quadratic action-value critics. No supplied optimal actions.
    % r = lab.examples.cart_sac(23); disp(r.summary)
    if nargin<1, seed = 23; end
    validateattributes(seed,{'double'},{'real','integer','scalar','nonnegative','<',2^32})
    [plant,Q,R,K] = lab.examples.cart_setup();
    r.plant = plant;
    r.Q = Q;
    r.R = R;
    r.gamma = 0.96;
    r.seed = seed;
    r.alpha = [0.04 0.36];
    r.x0 = [1;0];
    r.t = 0:plant.dt:4;
    % Only this callback accesses the actual plant and reward at training.
    env = @(x,u) experience(x,u,plant,Q,R);
    for j = 1:2
        r.learned(j) = train(env,r.gamma,r.alpha(j),seed);
    end

    % A model-based cross-check, computed AFTER training. For discounted
    % regulation the Riccati recursion uses sqrt(gamma) times both A and B.
    [Kd,Pd] = lab.control.discrete_lqr(sqrt(r.gamma)*plant.A,sqrt(r.gamma)*plant.B,Q,R);
    r.K = K;
    r.Kdiscount = Kd;
    r.exactStd = sqrt(r.alpha/(R+r.gamma*plant.B'*Pd*plant.B));

    % Evaluate mean actions and sampled actions separately. Share the same
    % standardized test draws across temperatures, independent of training.
    testing = RandStream('mt19937ar','Seed',91023);
    noise = randn(testing,256,numel(r.t)-1);
    a = r.learned(1);
    b = r.learned(2);
    controllers = [-K;-Kd;a.theta;b.theta;a.theta;b.theta];
    spreads = [0 0 0 0 a.sigma b.sigma];
    names = ["LQR 1.1" "Discounted LQR" "Cool mean" "Warm mean" "Cool samples" "Warm samples"];
    for j = 1:numel(names)
        r.runs(j) = evaluate(env,r.x0,controllers(j,:),spreads(j),noise,r.gamma,names(j));
    end
    % Report Kp and Kv in the subtractive LQR convention, not actor coefficients.
    r.summary = table(names',-controllers(:,1),-controllers(:,2),spreads',...
        [r.runs.meanJ]',[r.runs.stdJ]',[r.runs.endRMS]',...
        'VariableNames',{'policy','Kp','Kv','stdN','meanJ','stdJ','endPositionRMS'});

    % A critic predicts the return after a forced first action, then a
    % stochastic continuation. Score held-out continuations independently.
    r.probe = inspectCritic(env,r.x0,a,r.gamma,r.alpha(1));
end

function tr = experience(x,u,plant,Q,R)
    next = plant.step(x,u);
    reward = -0.5*(sum(x.*(Q*x),1)+R*u.^2);
    tr = [x;u;reward;next];      % rows 1:2, 3, 4, 5:6
end

function a = train(env,gamma,alpha,seed)
    stream = RandStream('mt19937ar','Seed',seed);
    iterations = 350;
    capacity = 2048;
    batch = 192;
    replay = zeros(6,capacity);
    count = 0;
    theta = [0 0];                 % theta stores a row; mean = theta*x = -K*x
    logStd = 0;
    target = zeros(7,2);
    history = zeros(iterations,4);
    for k = 1:iterations
        % Collect using the evolving actor and keep transitions from older
        % policies. A 16-step data segment ends in a reset, not a terminal.
        segments = 1 + 15*(k==1);
        for j = 1:segments
            x = 2*rand(stream,2,1)-1;
            for step = 1:16
                u = theta*x+exp(logStd)*randn(stream);
                sample = env(x,u);
                replay(:,1+mod(count,capacity)) = sample;
                x = sample(5:6);
                count = count+1;
            end
        end

        % Each critic fits a different replay minibatch of soft Bellman
        % targets. Pair epsilon with -epsilon to reduce sampling variance.
        critic = zeros(7,2);
        for j = 1:2
            data = replay(:,randi(stream,min(count,capacity),1,batch));
            z = data(1:2,:);
            u = data(3,:);
            zp = data(5:6,:);
            eps1 = randn(stream,1,batch);
            noise = [eps1,-eps1];
            next = [zp,zp];
            action = theta*next + exp(logStd)*noise;
            logPi = -0.5*(noise.^2+log(2*pi))-logStd;
            soft = min(target'*features(next,action),[],1)-alpha*logPi;
            y = data(4,:) + gamma*mean(reshape(soft,batch,2),2)';
            F = features(z,u);
            critic(:,j) = F'\y';
        end

        % Reparameterized actor gradient. The derivative of -log(pi)
        % with respect to logStd along a sample path is exactly +1.
        s = [z,z];
        epsilon = randn(stream,1,batch);
        deviation = exp(logStd)*[epsilon,-epsilon];
        action = theta*s + deviation;
        [~,active] = min(critic'*features(s,action),[],1);
        w = critic(:,active);
        dQdu = 2*w(4,:).*action+w(6,:).*s(1,:)+w(7,:).*s(2,:);
        % Precondition the mean gradient by the state second moment.
        theta = theta+0.8*(dQdu*s')/(s*s'+1e-6*eye(2));
        logStd = logStd+0.5*(mean(dQdu.*deviation)+alpha);
        target = 0.6*target+0.4*critic;
        history(k,:) = [-theta exp(logStd) mean(y)];
    end
    a = struct('theta',theta,'sigma',exp(logStd),'critic',critic,'target',target,...
        'history',history,'transitions',count,'entropy',logStd+0.5*log(2*pi*exp(1)),...
        'buffer',replay);
end

function f = features(x,u)
    % Symmetry under (x,u) -> (-x,-u) removes all linear terms.
    p = x(1,:);
    v = x(2,:);
    f = [ones(size(u));p.^2;v.^2;u.^2;p.*v;p.*u;v.*u];
end

function r = evaluate(env,x0,theta,sigma,noise,gamma,name)
    [n,H] = size(noise);
    x = repmat(x0,1,n);
    first = zeros(6,H);
    returns = zeros(1,n);
    for k = 1:H
        u = theta*x+sigma*noise(:,k)';
        tr = env(x,u);
        first(:,k) = tr(:,1);
        returns = returns+gamma^(k-1)*tr(4,:);
        x = tr(5:6,:);
    end
    r = struct('name',name,'X',[x0 first(5:6,:)],'U',first(3,:),...
        'reward',first(4,:),'J',-returns,'meanJ',-mean(returns),...
        'stdJ',std(returns),'endRMS',sqrt(mean(x(1,:).^2)));
end

function q = inspectCritic(env,x0,a,gamma,alpha)
    u = -12:0.25:2;
    x = repmat(x0,1,numel(u));
    values = min(a.critic'*features(x,u),[],1);
    start = env(x,u);
    % Include entropy only after the forced action. Use the same draws for
    % every first force so differences do not reflect sampling luck.
    n = 128;
    m = numel(u);
    x = repmat(start(5:6,:),1,n);
    total = repmat(start(4,:),1,n);
    stream = RandStream('mt19937ar','Seed',91024);
    for k = 1:240
        e = repelem(randn(stream,1,n),m);
        tr = env(x,a.theta*x+a.sigma*e);
        logPi = -0.5*(e.^2+log(2*pi))-log(a.sigma);
        total = total+gamma^k*(tr(4,:)-alpha*logPi);
        x = tr(5:6,:);
    end
    q = table(u',start(4,:)',values',mean(reshape(total,m,n),2),...
        'VariableNames',{'force','reward','critic','rollout'});
end
