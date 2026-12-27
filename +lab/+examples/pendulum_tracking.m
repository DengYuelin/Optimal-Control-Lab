function results = pendulum_tracking(offset)
    % PENDULUM_TRACKING   Balance at the top, then track a feasible swing.
    % offset changes the initial angular error for the tracking trial.
    if nargin < 1, offset = 0.05; end
    validateattributes(offset,{'double'},{'scalar','finite','real'});
    obj = lab.systems.pendulum();
    Q = diag([5 1]);
    R = 0.5;
    H = 100;

    %% Design the upright regulator. Test two available motor torques.
    [~,A,B] = obj.step([pi;0],0);
    [K,P] = lab.control.discrete_lqr(A,B,Q,R);
    results.balance = release_from_rest(obj,K,H);
    results.balance.K = K;
    results.balance.P = P;

    %% First prescribe the angle, then solve for velocity and torque.
    p = lab.problem_setup(obj,[offset;0],H,Q,R,P);
    tau = min(p.tseq/2,1);
    theta = pi*(10*tau.^3 - 15*tau.^4 + 6*tau.^5);
    omega = [0 diff(theta)/obj.dt];
    p.Xref = [theta; omega];
    p.Uref = obj.I*diff(omega)/obj.dt + obj.m*obj.g*obj.l*sin(theta(1:H));

    %% Linearize at the reference state and input of each interval.
    Aseq = zeros(2,2,H);
    Bseq = zeros(2,1,H);
    for k = 1:H
        [~,Aseq(:,:,k),Bseq(:,:,k)] = obj.step(p.Xref(:,k),p.Uref(k));
    end
    Kseq = lab.control.finite_lqr(Aseq,Bseq,Q,R,P,H);

    %% Compare the same feedforward torque under three feedback choices.
    policies = [lab.feedback("Replay",zeros(1,2)),...
                lab.feedback("Upright LQR",K),lab.feedback("TVLQR",Kseq)];
    [runs,scores] = lab.compare(p,policies);
    scores = renamevars(scores,["positionRMSE","rmsForce","peakForce"],...
                               ["angleRMSE","rmsTorque","peakTorque"]);
    results.tracking.problem = p;
    results.tracking.policies = policies;
    results.tracking.Kseq = Kseq;
    results.tracking.runs = runs;
    results.tracking.scores = scores;
end

function balance = release_from_rest(obj,K,H)
    % The saturation study is separate from unconstrained swing tracking.
    % Save both the command and applied torque so clipping is visible.
    offset = (1:20)'*0.025;
    cap = [Inf 2];
    X = zeros(2,H+1,numel(offset),2);
    U = zeros(1,H,numel(offset),2);
    applied = U;
    terminal = zeros(numel(offset),2);
    for j = 1:2
        for i = 1:numel(offset)
            x = [pi-offset(i);0];
            X(:,1,i,j) = x;
            for k = 1:H
                u = -K*(x-[pi;0]);
                U(1,k,i,j) = u;
                applied(1,k,i,j) = max(-cap(j),min(u,cap(j)));
                x = obj.step(x,applied(1,k,i,j));
                X(:,k+1,i,j) = x;
            end
            terminal(i,j) = abs(x(1)-pi);
        end
    end
    balance.sweep = table(offset,terminal(:,1),terminal(:,2),...
        'VariableNames',{'offset','unlimitedError','limitedError'});
    balance.cap = cap;
    balance.X = X;
    balance.U = U;
    balance.applied = applied;
end
