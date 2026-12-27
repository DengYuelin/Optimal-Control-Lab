function [scores,curve] = score_noise_GP(model,S,plant,dt,experiment)
    % score_noise_GP   Evaluate a frozen fit using simulator information.
    % This routine is for scoring only. S contains unseen [state;command]
    % columns from closed-loop trials. The controller never receives Wtrue.
    validateattributes(S,{'double'},{'real','finite','nrows',5,'nonempty'});
    D = lab.cartpole.predict_noise_GP(model,S(5,:));
    C = model.pooled;
    n = size(S,2);
    kl = zeros(n,2);
    for i = 1:n
        F = lab.cartpole.noise_factor(S(1:4,i),S(5,i),plant,dt,experiment);
        Ltrue = chol(F*F','lower');
        G = D(:,:,i);
        kl(i,:) = [divergence(Ltrue,G*G'),divergence(Ltrue,C)];
    end
    % Low commands dominate a 20 s balance trajectory. Report sparse,
    % high-force intervals separately so the mean cannot conceal them.
    force = abs(S(5,:))';
    group = ["All";"Below 1";"1 to below 4";"4 and above"];
    mask = [true(n,1),force<1,force>=1 & force<4,force>=4];
    count = sum(mask,1)';
    averages = (double(mask)'*kl)./count;
    scores = table(group,count,averages(:,1),averages(:,2),...
        'VariableNames',{'forceBand','count','learnedKL','pooledKL'});
    if nargout < 2, return; end

    % The diagnostic grid is deliberately independent of bin occupancy.
    % Hold the state upright and query the same commands for every model.
    U = 0:0.1:16;
    D = lab.cartpole.predict_noise_GP(model,U);
    rows = zeros(numel(U),7);
    for i = 1:numel(U)
        F = lab.cartpole.noise_factor([0;pi;0;0],U(i),plant,dt,experiment);
        G = D(:,:,i);
        rows(i,:) = [U(i),compare(F*F'),compare(G*G'),compare(C)];
    end
    curve = array2table(rows,'VariableNames',{'force','trueStd','trueCorr',...
        'learnedStd','learnedCorr','pooledStd','pooledCorr'});
end

function out = compare(W)
    out = [sqrt(W(3,3)),W(3,4)/sqrt(W(3,3)*W(4,4))];
end

function kl = divergence(Ltrue,W)
    % Gaussian KL per transition in nats. The two means are set equal.
    L = chol(W,'lower');
    A = L \ Ltrue;
    kl = 0.5*(sum(A.^2,'all')-4) + sum(log(diag(L))-log(diag(Ltrue)));
end
