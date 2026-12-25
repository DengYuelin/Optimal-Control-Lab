function [history,data,Xref,Uref] = run_extension1(seedNumber)
    % RUN_EXTENSION1   Four learning rollouts with unknown process noise.
    % Example: [h,d] = run_extension1();  model = h(end).noiseGP;
    % The experimental setup knows the plant. The optimizer below receives
    % a full-state rollout function and a training seed, no plant settings.
    if nargin < 1, seedNumber = 748; end
    p = lab.cartpole.reference();
    obj_simu = p.obj_simu;
    dt = p.dt;
    Xref = p.Xref;
    Uref = p.Uref;
    opts = lab.cartpole.calibration(obj_simu,dt);
    rollout = @(X,U,K) lab.cartpole.execute_policy(X,U,K,obj_simu,dt,opts);
    learner = struct('seedNumber',seedNumber);
    [~,~,~,~,~,history,data] = lab.cartpole.GP_iLQG(Xref',Uref,p.maxiter,p.rounds,learner,rollout);
    if nargout==0
        fprintf('Round    Transitions    Nominal cost    Policy change (N)\n')
        fprintf('%5d %14d %15.2f %20.4f\n',...
            [0:numel(history)-1; [history.samples]; [history.J]; [history.change]])
    end
end
