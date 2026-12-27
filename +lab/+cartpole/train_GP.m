function GP = train_GP(S, Y, options)
    % train_GP   Fit four independent GPs to one-step cart-pole residuals.
    %   S(:,i) = [x_i; u_i] is 5-by-1. Y(:,i) = x_next - Phi_sim(x_i,u_i)
    %   is 4-by-1. Each column is one transition, not a whole trajectory.
    %   The caller chooses the training subset, and the simulator is added
    %   back to the predicted residual only when evaluating the dynamics.
    %
    %   GP = train_GP(S,Y) uses a zero residual prior and a squared exponential
    %   kernel with one length scale per input. Optional scalar struct fields:
    %     lengthScale  5 initial input scales, default max(2*std(S,0,2),1)
    %     signalStd    4 prior residual stds, default row RMS with 1e-6 floor
    %     noiseRatio   observation std / signal std in each output, default .05
    %     optimize     tune only the length scales by likelihood, default true
    %     maxIter      maximum number of coordinate sweeps, default 4
    %     jitter       numerical variance on the normalized diagonal, 1e-10
    %     sigmaFloor   minimum normalized latent std for prediction, 1e-7
    %
    %   One correlation kernel and a common noiseRatio let all outputs share
    %   a Cholesky factor. The implied observation std in physical units is
    %   GP.observationStd. This assumes independent errors with that fixed
    %   scale. Label noise here is distinct from the process noise propagated
    %   by iLQG. Set optimize=false for fixed hyperparameters.
    %
    %   See also predict_GP.

    arguments
        S (5,:) double {mustBeReal, mustBeFinite, mustBeNonempty}
        Y (4,:) double {mustBeReal, mustBeFinite, mustBeNonempty}
        options (1,1) struct = struct()
    end
    if size(S,2) ~= size(Y,2)
        error('cartpole:GP:SampleCount', ...
            'Every input column must have a corresponding residual column.');
    end
    GP = trainingOptions(S, Y, options);
    GP.inputs = S;
    GP.observationStd = GP.noiseRatio * GP.signalStd;

    % A zero-mean residual can have a nonzero sample mean. Dividing by a
    % scale without demeaning preserves the simulator as the prior mean.
    normalizedY = Y ./ GP.signalStd;
    diagonal = GP.noiseRatio^2 + GP.jitter;
    [score, GP.L] = logLikelihood(S, normalizedY, GP.lengthScale, diagonal);
    if ~isfinite(score)
        error('cartpole:GP:Covariance', ...
            'Training covariance is singular. Check repeated inputs and jitter.');
    end

    % Undo the change of output units in the density. It is constant
    % during the length-scale search, so only the score needs adjustment.
    logScale = size(S,2) * sum(log(GP.signalStd));
    GP.initialLogLikelihood = score - logScale;
    if GP.optimize && size(S,2) > 1
        [GP.lengthScale, score, GP.L] = tuneScales( ...
            S, normalizedY, GP.lengthScale, diagonal, GP.maxIter, score, GP.L);
    end
    GP.logLikelihood = score - logScale;

    % Gram = L*L'. Solve all four right-hand sides together. Using Y here
    % directly stores weights for predictions in physical output units.
    GP.weights = (GP.L' \ (GP.L \ Y'))';
end

function opts = trainingOptions(S, Y, options)
    opts.lengthScale = max(2*std(S,0,2), 1);
    opts.signalStd = max(sqrt(mean(Y.^2,2)), 1e-6);
    opts.noiseRatio = 0.05;
    opts.optimize = true;
    opts.maxIter = 4;
    opts.jitter = 1e-10;
    opts.sigmaFloor = 1e-7;
    names = fieldnames(options);
    for j = 1:numel(names)
        name = names{j};
        if ~isfield(opts,name)
            error('cartpole:GP:Option', 'Unknown training option "%s".', name);
        end
        opts.(name) = options.(name);
    end
    positive = {'real','finite','positive','vector'};
    validateattributes(opts.lengthScale, {'double'}, [positive, {'numel',5}]);
    validateattributes(opts.signalStd, {'double'}, [positive, {'numel',4}]);
    opts.lengthScale = opts.lengthScale(:);
    opts.signalStd = opts.signalStd(:);
    nonnegative = {'real','finite','nonnegative','scalar'};
    validateattributes(opts.noiseRatio, {'double'}, nonnegative);
    validateattributes(opts.jitter, {'double'}, nonnegative);
    validateattributes(opts.sigmaFloor, {'double'}, {'scalar','real','finite','>',0,'<=',1});
    validateattributes(opts.maxIter, {'numeric'}, [nonnegative, {'integer'}]);
    validateattributes(opts.optimize, {'logical','numeric'}, {'scalar','binary'});
end

function [score, L] = logLikelihood(S, normalizedY, ell, diagonal)
    % Lee et al. use exp(-sum((distance/ell).^2)), without a factor 1/2.
    % Direct differences preserve accuracy near duplicate training inputs.
    n = size(S,2);
    squaredDistance = zeros(n,n);
    for j = 1:size(S,1)
        squaredDistance = squaredDistance + ((S(j,:)' - S(j,:))/ell(j)).^2;
    end
    Gram = exp(-squaredDistance);
    Gram(1:n+1:end) = 1 + diagonal;
    [L, flag] = chol(Gram,'lower');
    if flag ~= 0
        score = -Inf;
        return
    end
    % Sum the independent log densities. The common log determinant
    % appears once per output. The Cholesky solve gives the quadratic term.
    whitened = L \ normalizedY';
    outputs = size(normalizedY,1);
    score = -0.5*sum(whitened.^2,'all') ...
        - outputs*(sum(log(diag(L))) + 0.5*n*log(2*pi));
end

function [ell, score, L] = tuneScales(S, normalizedY, ell, diagonal, maxIter, score, L)
    % Deterministic search in log space, so trial scales stay positive.
    % Compare both directions to the same starting point on each axis.
    % Halve the search radius where neither direction improves the fit.
    step = log(2)*ones(size(ell));
    for sweep = 1:maxIter
        for j = 1:numel(ell)
            center = ell(j);
            for direction = [-1, 1]
                candidate = ell;
                candidate(j) = center * exp(direction*step(j));
                [trialScore, trialL] = logLikelihood(S, normalizedY, candidate, diagonal);
                if trialScore > score
                    ell = candidate;
                    score = trialScore;
                    L = trialL;
                end
            end
            if ell(j) == center
                step(j) = step(j)/2;
            end
        end
    end
end
