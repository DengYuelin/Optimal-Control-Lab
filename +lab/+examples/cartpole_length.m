function d = cartpole_length(p)
    % CARTPOLE_LENGTH   Separate integration error from a wrong pole length.
    % Replay the 1.8 forces once. Each prediction starts at a recorded state,
    % with the same command held throughout the 50 ms sample.
    if nargin < 1, p = lab.cartpole.reference(); end
    plant = lab.cartpole.test_plant();
    nominal = p.obj_simu;
    known = nominal;
    known.l = plant.l;    % Only the explicit benchmark gets this parameter.

    %% Use a finer numerical reference than any of the predictors.
    U = p.Uref;
    X = zeros(size(p.Xref));
    X(:,1) = p.Xref(:,1);
    referenceSubsteps = 32;
    for k = 1:numel(U)
        X(:,k+1) = advance(X(:,k),U(k),plant,p.dt,referenceSubsteps);
    end

    %% Double the RK4 resolution without changing the record or sample time.
    substeps = [1;2;4;8];
    stepSeconds = p.dt./substeps;
    nominalResidual = zeros(4,numel(U),numel(substeps));
    knownResidual = nominalResidual;
    for i = 1:numel(substeps)
        for k = 1:numel(U)
            x = X(:,k);
            nominalResidual(:,k,i) = X(:,k+1)-advance(x,U(k),nominal,p.dt,substeps(i));
            knownResidual(:,k,i) = X(:,k+1)-advance(x,U(k),known,p.dt,substeps(i));
        end
    end

    % The four-state norm follows fit_length. Use row 4 alone for rad/s.
    score = @(e) reshape(sqrt(mean(sum(e.^2,1),2)),[],1);
    nominalRMSE = score(nominalResidual);
    knownRMSE = score(knownResidual);
    nominalOmegaRMSE = score(nominalResidual(4,:,:));
    knownOmegaRMSE = score(knownResidual(4,:,:));
    d.summary = table(substeps,stepSeconds,nominalRMSE,knownRMSE,...
        nominalOmegaRMSE,knownOmegaRMSE);
    d.X = X;
    d.U = U;
    d.tseq = p.tseq;
    d.referenceSubsteps = referenceSubsteps;
    d.nominalLength = nominal.l;
    d.trueLength = plant.l;
    d.nominalResidual = nominalResidual;
    d.knownResidual = knownResidual;
    % Same estimator as the original lab, using one RK4 step per sample.
    d.lhat = lab.cartpole.fit_length(X,U,nominal,p.dt);
end

function x = advance(x,u,obj,dt,n)
    for j = 1:n
        x = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,x,u,obj,dt/n);
    end
end
