function results = cartpole_identification(p)
    % CARTPOLE_IDENTIFICATION   Fit one rollout, then freeze and track.
    %% Use one complete rollout for identification
    plans = lab.cartpole.design_policy("Nominal",p);
    training = lab.cartpole.trace(plans,p);
    [lhat,curve] = lab.cartpole.fit_length(training.X,training.U,p.obj_simu,p.dt);
    fitted = p.obj_simu;
    fitted.l = lhat;

    %% Replan, keeping the target fixed. Only the benchmark sees the plant.
    plans(2) = lab.cartpole.design_policy("Identified",p,struct('model',fitted));
    plans(3) = lab.cartpole.design_policy("Known plant",p,struct('model',lab.cartpole.test_plant()));
    [summary,trials] = lab.cartpole.evaluate_cartpole(plans,p.Xref,p.obj_simu,p.dt,struct,1701);
    runs = arrayfun(@(plan) lab.cartpole.trace(plan,p),plans);
    replay = struct('name',"Open loop",'X',p.Xref,'U',p.Uref,'K',zeros(size(plans(1).K)));
    open = lab.cartpole.trace(replay,p);
    results = struct('Xref',p.Xref,'Uref',p.Uref,'tseq',p.tseq,'training',training,...
        'lhat',lhat,'curve',curve,'plans',plans,'runs',runs,'open',open,...
        'summary',summary,'trials',trials);
end
