function w = estimate(x,gp)
    % ESTIMATE   Posterior mean from the one-dimensional flight GP.
    if isempty(gp)
        w = zeros(3,numel(x));
    else
        w = gp.alpha*exp(-0.5*((gp.x(:)-x)/gp.width).^2);
    end
end
