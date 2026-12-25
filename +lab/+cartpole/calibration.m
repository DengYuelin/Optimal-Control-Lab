function opts = calibration(obj_simu,dt)
    % CALIBRATION   The known baseline shares this fixed motor direction.
    % During Extension 1 these parameters stay on the rollout side.
    opts = struct('processStd',0.001,'sensorStd',0.1,'forceStd',0.05,...
        'bias',2,'pnoise',true,'mnoise',false,'ekf',false);
    [~,~,opts.forceMap] = lab.cartpole.dynamics_dt_rk4(...
        @lab.cartpole.cartpole_ct,[0;pi;0;0],0,obj_simu,dt);
end
