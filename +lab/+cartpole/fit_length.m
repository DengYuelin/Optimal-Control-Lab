function [lhat,curve] = fit_length(X,U,obj,dt)
    % FIT_LENGTH   Replay each measured transition for a candidate length.
    % The fit receives neither the true length nor the planner's reference.
    arguments
        X (4,:) double {mustBeFinite,mustBeReal}
        U (1,:) double {mustBeFinite,mustBeReal,mustBeNonempty}
        obj (1,1) struct
        dt (1,1) double {mustBePositive}
    end
    assert(size(X,2)==numel(U)+1,'lab:LengthSamples','Use N states and N-1 commands.')
    cost = @(l) oneStepError(l,X,U,obj,dt);
    grid = linspace(0.5,2,31)';
    loss = arrayfun(cost,grid);
    if max(loss)-min(loss) <= 100*eps(max(1,max(loss)))
        error('lab:Unexcited','These transitions cannot identify a pole length.')
    end
    [~,i] = min(loss);
    % Refine around the best sampled length. Keep both endpoints eligible.
    lower = grid(max(1,i-1));
    upper = grid(min(numel(grid),i+1));
    [lhat,J] = fminbnd(cost,lower,upper,optimset('TolX',1e-10));
    if loss(i)<J, lhat = grid(i); end
    curve = table(grid,loss,'VariableNames',{'length','loss'});
end

function J = oneStepError(l,X,U,obj,dt)
    obj.l = l;
    e = zeros(size(X,1),numel(U));
    for k = 1:numel(U)
        predicted = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,X(:,k),U(k),obj,dt);
        e(:,k) = X(:,k+1)-predicted;
    end
    J = sum(e.^2,'all')/numel(U);
end
