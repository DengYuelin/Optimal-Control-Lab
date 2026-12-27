function [mu, sigma, Jmu, Jsigma] = predict_GP(GP, S)
    % predict_GP   Predict one-step residuals and their latent standard deviations.
    %   S is 5-by-n with columns [p; theta; v; omega; u].
    %   mu and sigma are 4-by-n in physical units. sigma excludes observation
    %   noise. For the mean dynamics, add mu to the simulator prediction once.
    %   For model uncertainty, use diag(sigma(:,k)) as the discrete noise
    %   factor. It already has the units of a one-step state increment.
    %
    %   Jmu(:,:,k) and Jsigma(:,:,k) are the 4-by-5 query Jacobians at S(:,k).
    %   Their last columns are the derivatives with respect to commanded force.
    %   Request just mu in the forward rollout to skip the covariance solves.
    %
    %   See also train_GP.

    arguments
        GP (1,1) struct
        S (5,:) double {mustBeReal, mustBeFinite}
    end

    % K(i,k) is the prior correlation between training input i and query k.
    % A rollout needs one query at a time. In the backward sweep we can
    % evaluate all queries at once without building an n-by-n test kernel.
    queries = size(S,2);
    if queries == 1
        distance = (GP.inputs - S) ./ GP.lengthScale;
        K = exp(-sum(distance.^2,1))';
    else
        squaredDistance = zeros(size(GP.inputs,2),queries);
        for j = 1:5
            delta = GP.inputs(j,:)' - S(j,:);
            squaredDistance = squaredDistance + (delta/GP.lengthScale(j)).^2;
        end
        K = exp(-squaredDistance);
    end
    mu = GP.weights * K;
    if nargout < 2
        return
    end

    % With H = L*L', k'*H^(-1)*k equals the squared norm of L\k.
    % Before rescaling, the latent prior variance at each query equals 1.
    whitened = GP.L \ K;
    variance = 1 - sum(whitened.^2,1);
    if any(variance < -1e-8)
        error('cartpole:GP:Variance', ...
            'Negative posterior variance. Check training conditioning and jitter.');
    end
    normalizedStd = sqrt(max(variance, GP.sigmaFloor^2));
    sigma = GP.signalStd .* normalizedStd;
    if nargout < 3
        return
    end

    Jmu = zeros(4,5,queries);
    if nargout == 4
        Jsigma = zeros(4,5,queries);
        beta = GP.L' \ whitened;
        clipped = variance <= GP.sigmaFloor^2;
    end
    for j = 1:5
        % Differentiate each kernel entry with respect to the QUERY.
        % The sign is positive for (training coordinate - query coordinate).
        delta = GP.inputs(j,:)' - S(j,:);
        dK = (2/GP.lengthScale(j)^2) * (delta .* K);
        Jmu(:,j,:) = reshape(GP.weights*dK, 4,1,queries);
        if nargout == 4
            % d(variance) = -2*dk'*beta. The factor 2 cancels when
            % differentiating sqrt(variance). A clipped std is constant.
            dStd = -sum(dK .* beta,1) ./ normalizedStd;
            dStd(clipped) = 0;
            Jsigma(:,j,:) = reshape(GP.signalStd .* dStd, 4,1,queries);
        end
    end
end
