function [summary,trials] = sensor_trials(plans,p,seeds)
    % SENSOR_TRIALS   Compare the initial policy on raw readings, then
    % every supplied policy with the EKF. Reset the stream for each trial.
    opts = lab.cartpole.calibration(p.obj_simu,p.dt);
    opts.mnoise = true;
    levels = [0.02 0.10];
    scores = cell(numel(levels),1);
    rows = cell(numel(levels),1);
    for j = 1:numel(levels)
        opts.sensorStd = levels(j);
        opts.ekf = false;
        [a,raw] = lab.cartpole.evaluate_cartpole(plans(1),p.Xref,p.obj_simu,p.dt,opts,seeds);
        opts.ekf = true;
        [b,filtered] = lab.cartpole.evaluate_cartpole(plans,p.Xref,p.obj_simu,p.dt,opts,seeds);
        filtered.policy = filtered.policy + " + EKF";
        b.policy = b.policy + " + EKF";
        scores{j} = [a;b];
        scores{j}.sensorStd = repmat(levels(j),height(scores{j}),1);
        rows{j} = [raw;filtered];
        rows{j}.sensorStd = repmat(levels(j),height(rows{j}),1);
    end
    summary = vertcat(scores{:});
    trials = vertcat(rows{:});
end
