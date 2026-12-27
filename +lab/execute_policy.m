function [X,U,log] = execute_policy(p,policy,draws)
    % EXECUTE_POLICY   Close the loop on one plant with one fixed policy.
    % X is the true trajectory. Z is measured. Xfbk drives the controller.
    % eta stores accumulated tracking error. Z stores observations.
    % The plant receives U plus the bias and a random held input error.
    if nargin < 3, draws = lab.draw_noise(p,1); end
    [nu,H] = size(p.Uref);
    nx = numel(p.x0);
    ny = size(p.Hsensor,1);
    nIntegral = size(policy.integrate,1);
    Kseq = policy.K;
    assert(size(p.Hsensor,2)==nx && isequal(size(p.sensorBias),[ny 1]),...
        'lab:Observation','Check the measurement matrix and sensor offset.');
    assert(isequal(size(p.Xref),[nx H+1]) && numel(p.tseq)==H+1 && ...
        isequal(size(draws.force),[nu H]) && isequal(size(draws.sensor),[ny H+1]) && ...
        isequal(size(p.bias),[nu H]),'lab:Horizon','Check the reference and noise lengths.');
    assert(size(Kseq,1)==nu && size(Kseq,2)==nx+nIntegral && ...
        any(size(Kseq,3)==[1 H]),'lab:Gain','Check gain size and horizon.');

    X = zeros(nx,H+1);
    U = zeros(nu,H);
    Z = zeros(ny,H+1);
    Xfbk = X;
    eta = zeros(nIntegral,H+1);
    X(:,1) = p.x0;
    Z(:,1) = p.Hsensor*p.x0 + p.sensorBias + draws.sensor(:,1);
    if policy.source=="state"
        Xfbk(:,1) = p.x0;
    elseif isempty(policy.initial)
        assert(isequal(p.Hsensor,eye(nx)),'lab:Observation',...
            'Partial sensing needs an initial estimate from the first reading.');
        Xfbk(:,1) = Z(:,1);
    else
        Xfbk(:,1) = policy.initial(Z(:,1));
    end
    assert(policy.source~="raw" || isequal(p.Hsensor,eye(nx)),...
        'lab:Observation','Raw feedback needs a full-state sensor.');
    assert(policy.source~="difference" || isequal(p.Hsensor,[1 0]),...
        'lab:Observation','Use a position sensor on a two-state cart for differencing.');
    Pi = zeros(nx);
    f = policy.filter;
    % f.H is the observation matrix Hobs. The scalar H counts commands.
    if policy.source=="kalman" && ~isfield(f,'H')
        f.H = eye(nx);
    end
    applied = zeros(nu,H);
    for k = 1:H
        % 1. Feedback at time k sees only information already available.
        e = Xfbk(:,k)-p.Xref(:,k);
        K = Kseq(:,:,min(k,size(Kseq,3)));
        U(:,k) = -K*[e; eta(:,k)];
        if policy.feedforward
            U(:,k) = U(:,k) + p.Uref(:,k);
        end
        if nIntegral>0
            eta(:,k+1) = eta(:,k) + policy.integrate*e;
        end

        % 2. Advance the plant. Never pass this realized input to the filter.
        applied(:,k) = U(:,k) + p.bias(:,k) + draws.force(:,k);
        X(:,k+1) = p.step(X(:,k),applied(:,k));
        assert(all(isfinite(X(:,k+1))),'lab:Diverged','Nonfinite state at interval %d.',k);
        Z(:,k+1) = p.Hsensor*X(:,k+1) + p.sensorBias + draws.sensor(:,k+1);

        % 3. Choose what will be available at time k+1.
        switch policy.source
            case "state"
                Xfbk(:,k+1) = X(:,k+1);
            case "raw"
                Xfbk(:,k+1) = Z(:,k+1);
            case "difference"
                % The backward difference estimates the interval average.
                Xfbk(:,k+1) = [Z(k+1); (Z(k+1)-Z(k))/p.dt];
            case "kalman"
                [Xfbk(:,k+1),Pi] = lab.control.kalman_step(Xfbk(:,k),Pi,U(:,k),...
                    Z(:,k+1),f.A,f.B,f.W,f.V,f.H);
            otherwise
                error('lab:Feedback','Unknown feedback source.');
        end
    end
    log = struct('name',policy.name,'X',X,'U',U,'Z',Z,'Xfbk',Xfbk,...
        'integral',eta,'applied',applied,'forceNoise',draws.force,...
        'sensorNoise',draws.sensor,'J',lab.getCost(X,U,p));
end
