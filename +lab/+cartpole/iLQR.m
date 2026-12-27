function [Xg,Ug,kseq,Kseq,Total_cost,info] = iLQR(f,XOUT,UOUT,maxiter,opts)
    % iLQR   Track the energy swing-up, penalizing force about zero.
    % Call lab.cartpole.iLQR(@lab.cartpole.cartpole_ct,Xref',Uref,5).
    % XOUT is N-by-4 (one state per row, also when N=4). Returned Xg
    % is 4-by-N. A 4-by-N input is also accepted if N differs from 4.
    % For MPC, opts.x0 is the measured state, independent of target and seed.
    % The optional sixth output keeps diagnostics separate from Total_cost.
    if nargin < 5, opts = struct; end
    if ~isfield(opts,'stochastic'), opts.stochastic = false; end
    if ~isfield(opts,'GP'), opts.GP = []; end
    if ~isfield(opts,'useVariance'), opts.useVariance = true; end
    [obj_simu,dt] = lab.cartpole.nominal_model();
    if isfield(opts,'model'), obj_simu = opts.model; end
    if isfield(opts,'dt'), dt = opts.dt; end
    Q = diag([100 100 100 100]);
    R = 1;
    Qf = Q;
    Xd = XOUT';
    if size(Xd,1) ~= 4, Xd = XOUT; end
    N = size(Xd,2);
    assert(size(Xd,1)==4 && N>=2 && numel(UOUT)==N-1,...
        'Expected N reference states and N-1 forces.');
    validateattributes(maxiter,{'numeric'},{'scalar','integer','nonnegative','finite'});
    assert(all(isfinite(Xd),'all') && all(isfinite(UOUT),'all'));
    U = reshape(UOUT,1,[]);
    if isfield(opts,'x0')
        validateattributes(opts.x0,{'double'},{'size',[4 1],'real','finite'});
    end

    % A long open-loop Euler swing-up drifts when replayed with RK4.
    % First compute just the stabilizing TVLQR gain along the reference.
    % This use of an infeasible reference is only to seed a feasible plan.
    if isfield(opts,'seed')
        X = opts.seed.X;
        U = opts.seed.U;
        Kseq = opts.seed.K;
    else
        X = Xd;
        [~,Kseq] = backward_pass(f,X,U,Xd,Q,R,Qf,obj_simu,dt,0,opts);
    end
    [X,U] = forward_pass(f,X,U,zeros(1,1,N-1),Kseq,0,obj_simu,dt,opts);
    Total_cost = lab.cartpole.getCost(X,U,Q,R,N,Xd,Qf);
    assert(isfinite(Total_cost),'Initial feedback rollout diverged. Check the seed.');
    info.cost = nan(1,maxiter+1);
    info.cost(1) = Total_cost;
    info.alpha = zeros(1,maxiter);
    info.saving = zeros(1,maxiter);
    info.stop = 'iteration limit';
    lambda = 0;
    passes = 0;
    for iter = 1:maxiter
        passes = iter;
        % Backward: one local quadratic problem per force.
        [kseq,Kseq,~,Pseq] = backward_pass(f,X,U,Xd,Q,R,Qf,obj_simu,dt,lambda,opts);
        % Forward: shrink only the feedforward part. Reject bad trials
        % without changing the nominal arrays used in the next attempt.
        % A stochastic improvement may trade more nominal effort for
        % less variance. Freeze this pass's value Hessians when comparing
        % trial step sizes. The weighting changes at the next iteration.
        before = Total_cost + variance_cost(X,U,Pseq,obj_simu,dt,opts);
        accepted = false;
        for alpha = 2.^(0:-1:-9)
            [Xnew,Unew] = forward_pass(f,X,U,kseq,Kseq,alpha,obj_simu,dt,opts);
            Jnew = lab.cartpole.getCost(Xnew,Unew,Q,R,N,Xd,Qf);
            if ~isfinite(Jnew), continue; end
            after = Jnew + variance_cost(Xnew,Unew,Pseq,obj_simu,dt,opts);
            if after < before
                accepted = true;
                break
            end
        end
        if accepted
            X = Xnew;
            U = Unew;
            Total_cost = Jnew;
            info.alpha(iter) = alpha;
            info.saving(iter) = before-after;
            lambda = lambda/10;
        else
            lambda = max(1e-4,10*lambda);
        end
        info.cost(iter+1) = Total_cost;
        if max(abs(kseq(:))) < 1e-4 && info.saving(iter) < 1e-7*max(1,before)
            info.stop = 'small update';
            break
        end
    end
    info.cost = info.cost(1:passes+1);
    info.alpha = info.alpha(1:passes);
    info.saving = info.saving(1:passes);
    % Recompute gains at the accepted trajectory. The remaining kseq is
    % diagnostic. Ug already includes all accepted feedforward changes.
    [kseq,Kseq,info.localValue] = backward_pass(f,X,U,Xd,Q,R,Qf,obj_simu,dt,0,opts);
    Xg = X;
    Ug = U;
end

function [kseq,Kseq,v,Pseq] = backward_pass(f,X,U,Xd,Q,R,Qf,obj,dt,lambda,opts)
    N = size(X,2);
    Pseq = zeros(4,4,N);
    pseq = zeros(4,N);
    Kseq = zeros(1,4,N-1);
    kseq = zeros(1,1,N-1);

    % Terminal boundary: no U(N). Keep constant, linear and quadratic
    % coefficients separate so a predicted saving cannot become a cost.
    e = X(:,N)-Xd(:,N);
    Pseq(:,:,N) = Qf;
    pseq(:,N) = Qf*e;
    v = 0.5*e'*Qf*e;
    % Q weights the tracking error. Qk below is the local action-value Hessian.
    Ck = blkdiag(Q,R);
    % All backward queries are known. Use one matrix solve for the batch.
    % The GP returns discrete residuals, so there is no extra dt factor.
    if ~isempty(opts.GP)
        S = [X(:,1:N-1); U];
        [~,sigma,Jmu,Jsigma] = lab.cartpole.predict_GP(opts.GP,S);
    end
    % Presence of noiseGP selects Extension 1. An empty fit means no
    % data yet, so even the first plan stays independent of the plant law.
    learningNoise = opts.stochastic && isfield(opts,'noiseGP');
    if learningNoise
        [process,Du] = lab.cartpole.predict_noise_GP(opts.noiseGP,U);
    end
    for k = N-1:-1:1
        [~,A,B] = lab.cartpole.dynamics_dt_rk4(f,X(:,k),U(k),obj,dt);
        Fk = [A B];
        if ~isempty(opts.GP)
            Fk = Fk + Jmu(:,:,k); % corrected mean derivatives w.r.t. [x;u]
        end
        e = X(:,k)-Xd(:,k);
        ck = [Q*e; R*U(k)];
        P = Pseq(:,:,k+1);
        Qk = Ck + Fk'*P*Fk;
        qk = ck + Fk'*pseq(:,k+1);
        q0 = v + 0.5*(e'*Q*e + R*U(k)^2);

        % iLQG extension (lesson 1.10). A factor column d_i
        % multiplies one independent unit draw. Its derivative J_i has
        % four rows and five columns ordered [p theta v omega u].
        if opts.stochastic
            if learningNoise
                physicalD = process(:,:,k);
                J = zeros(4,5,4);
                J(:,5,:) = reshape(Du(:,:,k),4,1,4);
            else
                [physicalD,J] = lab.cartpole.noise_factor(X(:,k),U(k),obj,dt,opts);
            end
            if ~isempty(opts.GP) && opts.useVariance
                % Each independent output adds a column sigma_j * e_j.
                % Jsigma is a derivative of STD, not variance. Its jth row
                % contributes only to state j in that column's Jacobian.
                learned = zeros(4,5,4);
                for j = 1:4
                    learned(j,:,j) = Jsigma(j,:,k);
                end
                D = [physicalD, diag(sigma(:,k))];
                J = cat(3,J,learned);
            else
                D = physicalD;
            end
            for i = 1:size(D,2)
                di = D(:,i);
                Ji = J(:,:,i);
                q0 = q0 + 0.5*di'*P*di;
                qk = qk + Ji'*P*di;
                Qk = Qk + Ji'*P*Ji;
            end
        end

        % Last row = force. G is the damped input block, not the horizon.
        G = Qk(5,5)+lambda;
        assert(isfinite(G) && G>0,'Invalid control curvature at step %d.',k);
        K = -Qk(5,1:4)/G;
        d = -qk(5)/G;
        Kseq(:,:,k) = K;
        kseq(:,:,k) = d;

        % Substitute delta_u = d + K*delta_x into the ORIGINAL quadratic.
        % This longer form of the Riccati update also works with damping.
        Pk = Qk(1:4,1:4) + K'*Qk(5,5)*K + K'*Qk(5,1:4) + Qk(1:4,5)*K;
        Pseq(:,:,k) = (Pk+Pk')/2;
        pseq(:,k) = qk(1:4) + K'*Qk(5,5)*d + K'*qk(5) + Qk(1:4,5)*d;
        v = q0 + d*qk(5) + 0.5*d*Qk(5,5)*d;
    end
end

function [Xnew,Unew] = forward_pass(f,X,U,kseq,Kseq,alpha,obj,dt,opts)
    Xnew = X;
    % The seed gains can already react to the new initial error at step 1.
    if isfield(opts,'x0'), Xnew(:,1) = opts.x0; end
    Unew = U;
    for k = 1:numel(U)
        Unew(k) = U(k) + alpha*kseq(:,:,k) + Kseq(:,:,k)*(Xnew(:,k)-X(:,k));
        Xnew(:,k+1) = lab.cartpole.dynamics_dt_rk4(f,Xnew(:,k),Unew(k),obj,dt);
        if ~isempty(opts.GP)
            % Correct the next state once, using the current state and force.
            S = [Xnew(:,k);Unew(k)];
            Xnew(:,k+1) = Xnew(:,k+1) + lab.cartpole.predict_GP(opts.GP,S);
        end
        if any(~isfinite(Xnew(:,k+1))) || norm(Xnew(:,k+1),inf)>1e6
            Xnew(:,k+1:end) = NaN; % reject by returning a nonfinite cost
            return
        end
    end
end

function penalty = variance_cost(X,U,Pseq,obj,dt,opts)
    % Local surrogate for backtracking, not a Monte Carlo cost estimate.
    % Keep 1/2 sum_i d_i'*P*d_i. Constant additive noise cancels from
    % the comparison. Use the actual new factors, holding P fixed.
    penalty = 0;
    if ~opts.stochastic, return; end
    learningNoise = isfield(opts,'noiseGP');
    if learningNoise
        % The learned factor may be nonlinear in the trial force.
        % Evaluate it at each candidate command, including near zero.
        process = lab.cartpole.predict_noise_GP(opts.noiseGP,U);
    else
        D = lab.cartpole.noise_factor(X(:,1),1,obj,dt,opts);
        % The baseline has a single motor column linear in u.
        b = D(:,5);
    end
    if ~isempty(opts.GP) && opts.useVariance
        [~,sigma] = lab.cartpole.predict_GP(opts.GP,[X(:,1:end-1);U]);
    else
        sigma = zeros(4,numel(U));
    end
    for k = 1:numel(U)
        P = Pseq(:,:,k+1);
        if learningNoise
            Dk = process(:,:,k);
            physical = sum(Dk.*(P*Dk),'all'); % trace(P*Dk*Dk')
        else
            physical = U(k)^2*(b'*P*b);
        end
        penalty = penalty + 0.5*(physical+diag(P)'*(sigma(:,k).^2));
    end
end
