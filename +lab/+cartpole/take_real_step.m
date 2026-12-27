function [xnext_ground_truth, xnext_sensor, processKick] = take_real_step(x, u, dt, pnoise, mnoise, disturbance, animate, opts)
    % TAKE_REAL_STEP   Advance the simulated plant and read its full-state sensor.
    % The last input is optional, so the original seven-input calls still work.
    % The first four noise draws perturb the four states. The fifth is a
    % signed force error shared by both accelerations. processKick reports
    % that force error, not the constant bias or the sensor noise.
    arguments
        x (4,1) double
        u (1,1) double
        dt (1,1) double {mustBePositive} = 0.05
        pnoise (1,1) logical = false
        mnoise (1,1) logical = false
        disturbance (1,1) logical = false
        animate (1,1) logical = false
        opts (1,1) struct = struct()
    end

    % Only the simulated plant needs the true parameters. The feedback
    % controller and the estimator use their own model of the cart-pole.
    if isfield(opts,'plant')
        obj_real = opts.plant;
    else
        obj_real = lab.cartpole.test_plant();
    end
    if ~isfield(opts,'bias'), opts.bias = 2; end
    if ~isfield(opts,'processStd'), opts.processStd = 0.001; end
    if ~isfield(opts,'forceStd'), opts.forceStd = 0.05; end
    if ~isfield(opts,'sensorStd'), opts.sensorStd = 0.1; end

    % A constant horizontal push changes the mean by acting through the
    % full dynamics. Only the commanded force scales the random error.
    offset = 0;
    if disturbance
        offset = opts.bias;
    end
    xnext_ground_truth = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.dynamics_ct, x, u + offset, obj_real, dt);

    % Use the same discrete noise factor as the planner. Its columns
    % already include the time scaling. The conditional covariance is D*D'.
    % Keep the draws inside the switches for reproducible paired trials.
    processKick = 0;
    if pnoise
        D = lab.cartpole.noise_factor(x, u, obj_real, dt, opts);
        xi = randn(5,1);
        xnext_ground_truth = xnext_ground_truth + D * xi;
        processKick = opts.forceStd * u * xi(5);
    end

    % The sensor reads the perturbed state. Its noise never changes the
    % physical state directly, and its covariance is sensorStd^2 * eye(4).
    xnext_sensor = xnext_ground_truth;
    if mnoise
        xnext_sensor = xnext_ground_truth + opts.sensorStd * randn(4,1);
    end
    if animate
        lab.cartpole.draw_cartpole(xnext_ground_truth, u + offset + processKick, obj_real)
    end
end
