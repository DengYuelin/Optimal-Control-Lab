function r = track_mpc(p,plan,opts,H,push,plant)
    % TRACK_MPC   Compare a fixed feedback policy (H=0) with H-step MPC.
    % H is the requested MPC lookahead. The full record has N-1 commands.
    % Both measure the state exactly. Only the simulator sees push and plant.
    validateattributes(H,{'numeric'},{'scalar','integer','nonnegative','finite'})
    N = size(p.Xref,2);
    validateattributes(push,{'double'},{'size',[1 N-1],'real','finite'})
    X = zeros(4,N);
    X(:,1) = p.Xref(:,1);
    U = zeros(1,N-1);
    ms = zeros(1,N-1);
    predictions = cell(1,N-1);
    warm = plan;
    opts.dt = p.dt;
    for k = 1:N-1
        timer = tic;
        if H==0
            U(k) = plan.U(k) + plan.K(:,:,k)*(X(:,k)-plan.X(:,k));
        elseif k==1 && H>=N-1
            % The offline solve already covers this entire first window.
            U(k) = plan.U(1);
            predictions{k} = plan;
        else
            % Slice the original reference. Only the initial state changes.
            last = min(k+H,N);
            steps = k:last-1;
            window.Xref = p.Xref(:,k:last);
            window.Uref = p.Uref(steps);
            window.maxiter = 1;  % one improvement sweep per sample
            opts.x0 = X(:,k);
            opts.seed = struct('X',warm.X(:,k:last),'U',warm.U(steps),...
                'K',warm.K(:,:,steps));
            next = lab.cartpole.design_policy(plan.name,window,opts);
            U(k) = next.U(1);    % only this command reaches the cart
            predictions{k} = next;

            % Absolute indices shift the seed on the next pass. The newly
            % exposed tail still contains the original offline policy.
            warm.X(:,steps) = next.X(:,1:end-1);
            warm.U(steps) = next.U;
            warm.K(:,:,steps) = next.K;
        end
        ms(k) = 1000*toc(timer);
        X(:,k+1) = lab.cartpole.take_real_step(X(:,k),U(k)+push(k),p.dt,...
            false,false,false,false,struct('plant',plant));
    end
    r = struct('X',X,'U',U,'ms',ms,'H',H,'predictions',{predictions},...
        'J',lab.cartpole.getCost(X,U,100*eye(4),1,N,p.Xref));
end
