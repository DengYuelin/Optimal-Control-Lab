function [S,Y] = collect_residuals(X,U,obj_simu,dt)
    % COLLECT_RESIDUALS   Each column is one observed transition.
    % During training we log exact simulated states, including any effects
    % of process noise. A sensor-based experiment needs a separate estimator.
    % The target is always relative to the original simulator. Subtracting
    % the previous GP here would forget the errors it already corrected.
    assert(size(X,1)==4 && size(X,2)==numel(U)+1,'Inconsistent transition count.');
    assert(all(isfinite(X),'all') && all(isfinite(U),'all'),...
        'A failed trajectory cannot be used as a complete training rollout.');
    S = [X(:,1:end-1); U(:)'];
    Y = zeros(4,numel(U));
    for k = 1:numel(U)
        prediction = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,X(:,k),U(k),obj_simu,dt);
        Y(:,k) = X(:,k+1) - prediction;
    end
end
