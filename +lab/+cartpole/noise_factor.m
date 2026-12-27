function [D,J] = noise_factor(~,u,obj,dt,opts)
    % NOISE_FACTOR   Discrete uncertainty in one transition, not sensor noise.
    % dx = D*xi with five independent unit Gaussian draws.
    % J(:,:,i) differentiates column i of D with respect to [x;u].
    if nargin < 5, opts = struct; end
    if ~isfield(opts,'processStd'), opts.processStd = 0.001; end
    if ~isfield(opts,'forceStd'), opts.forceStd = 0.05; end
    % Model the effect of a proportional motor error by the input response
    % at upright, held fixed throughout the swing. This is an explicit
    % noise model, not an approximation to the deterministic RK4 Jacobian.
    % Compute B0 once per change of physical model and sample interval.
    persistent lastParams B0
    params = [obj.mc,obj.mp,obj.l,obj.g,dt];
    if ~isequal(params,lastParams)
        [~,~,B0] = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,[0;pi;0;0],0,obj,dt);
        lastParams = params;
    end
    if isfield(opts,'forceMap')
        % A fixed, known motor channel can be shared across different
        % plants. The backward pass differentiates only its u multiplier.
        direction = opts.forceMap;
    else
        direction = B0;
    end
    D = [opts.processStd*eye(4), direction*(opts.forceStd*u)];
    if nargout > 1
        J = zeros(4,5,5);
        % A zero command has no random motor kick, but the derivative
        % remains nonzero. The Hessian sees this even at equilibrium.
        J(:,5,5) = direction*opts.forceStd;
    end
end
