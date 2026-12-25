function [X,U,log] = execute_policy(p,policy,draws)
    % EXECUTE_POLICY   Close the loop on one plant with one fixed policy.
    % X is the true trajectory. Z is measured. Xfbk drives the controller.
    % The plant receives U plus the bias and a random held input error.
    if nargin < 3, draws = lab.draw_noise(p,1); end
    [nu,H] = size(p.Uref);
    nx = numel(p.x0);
    nz = size(policy.integrate,1);
    Kseq = policy.K;
    assert(isequal(size(p.Xref),[nx H+1]) && numel(p.tseq)==H+1 && ...
        isequal(size(draws.force),[nu H]) && isequal(size(draws.sensor),[nx H+1]) && ...
        isequal(size(p.bias),[nu H]),'lab:Horizon','Check the reference and noise lengths.');
    assert(size(Kseq,1)==nu && size(Kseq,2)==nx+nz && ...
        any(size(Kseq,3)==[1 H]),'lab:Gain','Check gain size and horizon.');

    X = zeros(nx,H+1);
    U = zeros(nu,H);
    Z = X;
    Xfbk = X;
    z = zeros(nz,H+1);
    X(:,1) = p.x0;
    Z(:,1) = p.x0;
    Xfbk(:,1) = p.x0;                 % exact initialization in this lab
    P = zeros(nx);
    f = policy.filter;
    applied = zeros(nu,H);
    for k = 1:H
        % 1. Feedback at time k sees only information already available.
        e = Xfbk(:,k)-p.Xref(:,k);
        K = Kseq(:,:,min(k,size(Kseq,3)));
        U(:,k) = -K*[e; z(:,k)];
        if policy.feedforward
            U(:,k) = U(:,k) + p.Uref(:,k);
        end
        if nz>0
            z(:,k+1) = z(:,k) + policy.integrate*e;
        end

        % 2. Advance the plant. Never pass this realized input to the filter.
        applied(:,k) = U(:,k) + p.bias(:,k) + draws.force(:,k);
        X(:,k+1) = p.step(X(:,k),applied(:,k));
        assert(all(isfinite(X(:,k+1))),'lab:Diverged','Nonfinite state at interval %d.',k);
        Z(:,k+1) = X(:,k+1) + draws.sensor(:,k+1);

        % 3. Choose what will be available at time k+1.
        switch policy.source
            case "state"
                Xfbk(:,k+1) = X(:,k+1);
            case "raw"
                Xfbk(:,k+1) = Z(:,k+1);
            case "kalman"
                [Xfbk(:,k+1),P] = lab.control.kalman_step(Xfbk(:,k),P,U(:,k),...
                    Z(:,k+1),f.A,f.B,f.W,f.V);
            otherwise
                error('lab:Feedback','Unknown feedback source.');
        end
    end
    log = struct('name',policy.name,'X',X,'U',U,'Z',Z,'Xfbk',Xfbk,...
        'integral',z,'applied',applied,'forceNoise',draws.force,...
        'sensorNoise',draws.sensor,'J',lab.getCost(X,U,p));
end
