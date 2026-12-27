function [xnext_ground_truth, xnext_sensor] = take_step(x, u, obj, dt, method, V, W, disturbance, animate)
    % TAKE_STEP   Replay one step of the original cart-pole demonstration.
    % V and W multiply independent standard normal vectors. Their
    % covariances are V*V' and W*W'. Pass animate=false for headless use.
    arguments
        x (4,1) double
        u (1,1) double
        obj (1,1) struct
        dt (1,1) double {mustBePositive} = 0.05
        method (1,1) string = "euler"
        V double = 0
        W double = 0
        disturbance (1,1) double = 0
        animate (1,1) logical = true
    end

    % Both integrators take the continuous dynamics as their first input.
    switch lower(method)
        case "euler"
            xnext_ground_truth = lab.cartpole.dynamics_dt_euler(@lab.cartpole.dynamics_ct, x, u + disturbance, obj, dt);
        case "rk4"
            xnext_ground_truth = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.dynamics_ct, x, u + disturbance, obj, dt);
        otherwise
            error('take_step:UnknownMethod', 'Choose Euler or RK4.');
    end

    if any(V(:))
        xnext_ground_truth = xnext_ground_truth + V * randn(4,1);
    end
    xnext_sensor = xnext_ground_truth;
    if any(W(:))
        xnext_sensor = xnext_sensor + W * randn(4,1);
    end
    if animate
        lab.cartpole.draw_cartpole(xnext_ground_truth, u + disturbance, obj)
    end
end
