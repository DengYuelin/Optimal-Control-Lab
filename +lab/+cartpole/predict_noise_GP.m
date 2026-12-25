function [D,Du] = predict_noise_GP(model,U)
    % PREDICT_NOISE_GP   D(:,:,k)*D(:,:,k)' estimates one-step covariance.
    % Du is the derivative of each noise column w.r.t. the current force.
    % State derivatives vanish for this command-dependent family.
    validateattributes(U,{'double'},{'row','real','finite','nonempty'});
    n = numel(U);
    if isempty(model)
        % No data yet. Never fall back to the known-noise baseline.
        D = zeros(4,4,n);
        if nargout > 1, Du = D; end
        return
    end
    a = 0.5*log1p(U(:).^2);
    [K,dK] = noise_kernel(a,model.center',model.ell);
    delta = K*model.alpha;                 % n-by-4 change in log variance
    logVariance = model.level' + max(-9,min(9,delta));
    scale = exp(0.5*logVariance);          % multiply unit draws by std
    D = model.V .* reshape(scale',1,4,n);
    if nargout > 1
        da = U(:)./(1+U(:).^2);
        slope = (dK*model.alpha).*da;
        slope(abs(delta)>=9) = 0;          % hold clipped predictions fixed
        Du = D .* reshape(0.5*slope',1,4,n);
    end
end
