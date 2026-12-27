function [X,U,Z,Xfbk,kick] = execute_policy(Xg,Ug,Kseq,obj_simu,dt,opts)
    % EXECUTE_POLICY   Track a fixed nominal plan on the simulated plant.
    % Xg(:,k) is the planned state and Ug(k) is the accepted force.
    % Signed Kseq: add Kseq(:,:,k)*(Xfbk(:,k)-Xg(:,k)) to Ug(k).
    % X, Z and Xfbk store truth, sensor readings and feedback respectively.
    % U contains commands, and kick reports the signed random motor errors.
    %
    % Set opts.pnoise, .mnoise, .disturbance and .ekf independently.
    % The first observation is exact. All subsequent observation noise is
    % generated after the plant moves. Failed trials retain a NaN suffix.
    arguments
        Xg (4,:) double
        Ug (1,:) double
        Kseq (1,4,:) double
        obj_simu (1,1) struct
        dt (1,1) double {mustBePositive} = 0.05
        opts (1,1) struct = struct()
    end
    N = size(Xg,2);
    if N < 1 || numel(Ug) ~= N-1 || size(Kseq,3) ~= N-1
        error('execute_policy:Horizon', 'Use N states and N-1 commands and feedback gains.');
    end

    if ~isfield(opts,'pnoise'), opts.pnoise = false; end
    if ~isfield(opts,'mnoise'), opts.mnoise = false; end
    if ~isfield(opts,'disturbance'), opts.disturbance = false; end
    if ~isfield(opts,'ekf'), opts.ekf = false; end
    if ~isfield(opts,'sensorStd'), opts.sensorStd = 0.1; end
    if ~isfield(opts,'modelStd'), opts.modelStd = 0.01; end

    % Hobs = eye(4). With an exact full-state reading the posterior is the
    % observation itself, even when both covariances vanish.
    useFilter = opts.ekf && opts.mnoise && opts.sensorStd > 0;
    Pi = zeros(4);                       % known initial state
    V = opts.sensorStd^2 * eye(4);        % measurement covariance
    Wmodel = opts.modelStd^2 * eye(4);    % extra uncertainty in the predictor

    X = nan(4,N);
    Z = nan(4,N);
    Xfbk = nan(4,N);
    U = nan(1,N-1);
    kick = nan(1,N-1);
    X(:,1) = Xg(:,1);
    Z(:,1) = X(:,1);
    Xfbk(:,1) = X(:,1);

    for k = 1:N-1
        % The accepted Ug already includes the feedforward correction.
        % The controller can see only the measurement or its estimate.
        xFbk = Xfbk(:,k);
        u = Ug(k) + Kseq(:,:,k) * (xFbk - Xg(:,k));
        if ~isfinite(u), break; end

        [xnext,znext,forceError] = lab.cartpole.take_real_step(X(:,k), u, dt, ...
            opts.pnoise, opts.mnoise, opts.disturbance, false, opts);
        if diverged(xnext) || diverged(znext), break; end

        if useFilter
            % The filter knows the command but has no access to the true
            % pole length, the external bias, or the realized force error.
            % Hold the applied command fixed when differentiating RK4.
            [xPred,A,~] = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct, xFbk, u, obj_simu, dt);
            PiPred = A * Pi * A' + Wmodel;
            if opts.pnoise
                D = lab.cartpole.noise_factor(xFbk, u, obj_simu, dt, opts);
                PiPred = PiPred + D * D';
            end
            if diverged(xPred) || any(~isfinite(PiPred),'all'), break; end

            % The innovation compares quantities at k+1. Use the Joseph
            % covariance update and remove roundoff asymmetry explicitly.
            Ke = PiPred / (PiPred + V);
            xnextFbk = xPred + Ke * (znext - xPred);
            IminusK = eye(4) - Ke;
            Pi = IminusK * PiPred * IminusK' + Ke * V * Ke';
            Pi = (Pi + Pi') / 2;
            if diverged(xnextFbk) || any(~isfinite(Pi),'all'), break; end
        else
            xnextFbk = znext;
        end

        % Commit a complete transition only. All unexecuted intervals
        % remain NaN so a failed rollout cannot score as a zero-cost tail.
        U(k) = u;
        kick(k) = forceError;
        X(:,k+1) = xnext;
        Z(:,k+1) = znext;
        Xfbk(:,k+1) = xnextFbk;
    end
end

function failed = diverged(x)
    % Stop runaway integration well outside the normalized swing-up range
    % before the next evaluation squares an overflowing angular velocity.
    failed = any(~isfinite(x)) || any(abs(x) > 1e6);
end
