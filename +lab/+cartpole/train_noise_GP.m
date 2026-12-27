function model = train_noise_GP(S,Y,obj,dt)
    % train_noise_GP   Learning process noise, an extension of lesson 1.11.
    % Inputs are ordinary rollout data. S(:,i) = [x_i;u_i] and
    % Y(:,i) = x_{i+1} - Phi_sim(x_i,u_i), as in collect_residuals.
    % obj is the NOMINAL simulator. This fit cannot see a motor error,
    % a plant parameter, or the plant's process covariance.
    if nargin < 3, obj = lab.cartpole.nominal_model(); end
    if nargin < 4, [~,dt] = lab.cartpole.nominal_model(); end
    validateattributes(S,{'double'},{'2d','real','finite','nrows',5});
    n = size(S,2);
    validateattributes(Y,{'double'},{'real','finite','size',[4 n]});
    if n < 5
        error('cartpole:noise:TooFew','Five folds require at least five transitions.');
    end

    % 1. The mean GP used for control stays exactly as in the baseline.
    % Use a separate low-dimensional predictor only to remove systematic
    % length effects before squaring errors. Each sample is held out once.
    E = remove_length_trend(S,Y,obj,dt);
    model.count = n;
    model.pooled = (E*E')/n;
    % 2. One input disturbance can affect several state components. Learn
    % its directions from pooled errors, rather than assuming four sensors
    % or velocities fluctuate independently. The basis stays fixed over u.
    [V,eigenvalues] = eig(model.pooled,'vector');
    [levels,order] = sort(eigenvalues,'descend');
    model.V = V(:,order);
    R = model.V'*E;
    model.level = log(max(levels,1e-16));       % 4 log prior variances

    % 3. In course units the force scale is 1 N. A smooth even feature
    % pools both signs and allocates fewer bins to the sparsely seen tail.
    a = 0.5*log1p(S(5,:).^2);
    [~,~,group] = unique(floor(a(:)/0.18));
    model.binCount = accumarray(group,1);
    model.center = accumarray(group,a(:),[],@mean);
    means = zeros(numel(model.center),4);
    for j = 1:4
        means(:,j) = accumarray(group,R(j,:)'.^2,[],@mean);
    end

    % 4. A bin mean square times m/variance is approximately chi-square(m).
    % Correct the systematic log bias, then give sparse bins less weight.
    q = model.binCount/2;
    target = log(max(means,1e-16)) - psi(q) + log(q);
    observationVariance = psi(1,q);
    % 5. Four independent log variance GPs share the same B-by-B matrix.
    % Divide by the two triangular factors instead of forming an inverse.
    model.ell = 0.7;
    K = noise_kernel(model.center,model.center',model.ell);
    L = chol(K + diag(observationVariance + 1e-10),'lower');
    model.alpha = L' \ (L \ (target-model.level'));
end

function E = remove_length_trend(S,Y,obj,dt)
    % a_cart contains l and a_pole contains 1/l. Probe two directions
    % around l_nominal. The coefficients can extrapolate outside +/-10%.
    % No new transitions are requested from the simulated experiment.
    shorter = obj;
    longer = obj;
    shorter.l = 0.9*obj.l;
    longer.l = 1.1*obj.l;
    n = size(S,2);
    Phi = zeros(4*n,2);
    for i = 1:n
        x = S(1:4,i);
        u = S(5,i);
        base = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,x,u,obj,dt);
        rows = (4*i-3):(4*i);
        Phi(rows,1) = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,x,u,shorter,dt) - base;
        Phi(rows,2) = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,x,u,longer,dt) - base;
    end
    % Keep all four coordinates of a transition in the same fold.
    fold = repelem(mod((0:n-1)',5)+1,4);
    e = zeros(4*n,1);
    for f = 1:5
        fit = (fold ~= f);
        M = Phi(fit,:);
        G = M'*M;
        lambda = 1e-6*max(trace(G),1e-12);
        beta = (G + lambda*eye(2)) \ (M'*Y(fit));
        e(~fit) = Y(~fit) - Phi(~fit,:)*beta;
    end
    E = reshape(e,4,n);
end
