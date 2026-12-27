function r = pendulum_gradient(U)
    % PENDULUM_GRADIENT   What does one torque change cost over the full swing?
    % r = lab.examples.pendulum_gradient(); disp(r.summary)
    % Keep the other commands fixed for every derivative in this experiment.
    [~,p] = lab.examples.pendulum_target();
    H = numel(p.Uref);
    if nargin<1
        % Start at zero torque but visit different angles along the rollout.
        U = 1.5*sin(pi*p.tseq(1:H));
    end
    validateattributes(U,{'double'},{'real','finite','size',[1 H]});
    [J,X] = objective(p,U);

    %% Two independent derivatives of the same sampled step.
    % Each call restarts the seeds at the current [angle, speed, torque].
    seeds = eye(3);
    manual = zeros(2,3,H);
    auto = zeros(2,3,H);
    for k = 1:H
        [~,A,B] = p.step(X(:,k),U(k));
        manual(:,:,k) = [A B];
        angle = lab.examples.Dual(X(1,k),seeds(1,:));
        speed = lab.examples.Dual(X(2,k),seeds(2,:));
        torque = lab.examples.Dual(U(k),seeds(3,:));
        next = p.step([angle;speed],torque);
        auto(:,:,k) = [next(1).tangent; next(2).tangent];
    end
    jacobianError = reshape(max(abs(manual-auto),[],[1 2]),1,H);

    %% One reverse pass gives the derivative of J for all H commands.
    e = X-p.Xref;
    lambda = zeros(size(X));
    lambda(:,end) = p.Qf*e(:,end);
    direct = p.R*(U-p.Uref);
    future = zeros(1,H);
    for k = H:-1:1
        A = manual(:,1:2,k);
        B = manual(:,3,k);
        future(k) = B'*lambda(:,k+1);
        lambda(:,k) = p.Q*e(:,k) + A'*lambda(:,k+1);
    end
    gradient = direct + future;

    %% Independent check: perturb one command, rerun the nonlinear model.
    exponent = (1:9)';
    step = 10.^(-exponent);
    fd = zeros(numel(step),H);
    for i = 1:numel(step)
        for k = 1:H
            dU = zeros(size(U));
            dU(k) = step(i);
            fd(i,k) = (objective(p,U+dU)-objective(p,U-dU))/(2*step(i));
        end
    end
    central = fd(exponent==4,:);    % 1e-4 N m
    maxError = max(abs(fd-gradient),[],2);

    %% The first command has zero direct slope in the default example.
    delta = (-2:0.1:2)';
    predicted = gradient(1)*delta;
    actual = zeros(size(delta));
    endAngleChange = zeros(size(delta));
    for i = 1:numel(delta)
        trial = U;
        trial(1) = U(1)+delta(i);
        [trialCost,trajectory] = objective(p,trial);
        actual(i) = trialCost-J;
        endAngleChange(i) = trajectory(1,end)-X(1,end);
    end

    r = struct('problem',p,'X',X,'U',U,'J',J,'manual',manual,'auto',auto,...
        'jacobianError',jacobianError,'lambda',lambda,'direct',direct,...
        'future',future,'gradient',gradient,'central',central);
    r.sweep = table(step,maxError);
    r.kick = table(delta,endAngleChange,actual,predicted);
    r.summary = table(J,gradient(1),max(jacobianError),max(abs(central-gradient)),...
        'VariableNames',{'J','firstGradient','maxJacobianError','maxGradientError'});
end

function [J,X] = objective(p,U)
    X = zeros(size(p.Xref));
    X(:,1) = p.x0;
    for k = 1:numel(U)
        X(:,k+1) = p.step(X(:,k),U(k));
    end
    J = lab.getCost(X,U,p);
end
