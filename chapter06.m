function [results,fig] = chapter06(visible)
    % CHAPTER06   Does the controller need to know how the motor scatters?
    if nargin<1, visible=get(groot,'DefaultFigureVisible'); end
    p = lab.cartpole.reference();
    process = lab.cartpole.calibration(p.obj_simu,p.dt);
    known = process;
    known.stochastic = true;
    additive = known;
    additive.forceStd = 0;
    wrong = known;
    wrong.forceStd = 2*known.forceStd;

    %% Compare four assumptions. The real process law stays fixed.
    plans = lab.cartpole.design_policy("iLQR",p);
    plans(2) = lab.cartpole.design_policy("Additive only",p,additive);
    plans(3) = lab.cartpole.design_policy("iLQG",p,known);
    plans(4) = lab.cartpole.design_policy("Twice the motor std",p,wrong);
    additiveGainError = max(abs(plans(1).K-plans(2).K),[],'all');
    seeds = 9001:9020;
    [summary,trials] = lab.cartpole.evaluate_cartpole(plans,p.Xref,p.obj_simu,p.dt,process,seeds);

    %% Change the information at execution without replanning
    [sensors,sensorTrials] = lab.cartpole.sensor_trials(plans([1 3]),p,seeds);
    noisy = process;
    noisy.mnoise = true;
    noisy.sensorStd = 0.02;
    raw = lab.cartpole.trace(plans(1),p,noisy);
    noisy.ekf = true;
    filtered = lab.cartpole.trace(plans(1),p,noisy);
    results = struct('plans',plans,'additiveGainError',additiveGainError,...
        'summary',summary,'trials',trials,'sensors',sensors,'sensorTrials',sensorTrials,...
        'raw',raw,'filtered',filtered,'tseq',p.tseq);

    %% Keep the two sources of noise separate in the plots
    fig = figure('Name','Stochastic planning and estimation','Visible',visible,...
        'Color','w','Position',[90 90 1080 650]);
    layout = tiledlayout(fig,2,2,'Padding','compact','TileSpacing','compact');
    title(layout,'Motor uncertainty in planning and sensor uncertainty in feedback')
    nexttile
    t = p.tseq(1:end-1);
    plot(t,[plans(1).U;plans(3).U;plans(4).U]','LineWidth',1.15)
    title('A   Nominal forces'), ylabel('Force (N)'), xlabel('Time (s)')
    legend('iLQR','iLQG','Twice the motor std','Location','best'), grid on
    nexttile
    cost = reshape(trials.J,numel(seeds),[]);
    plot(seeds-9000,cost(:,[3 4])-cost(:,1),'.-','MarkerSize',12)
    yline(0,'--','HandleVisibility','off')
    title('B   Matched process draws'), ylabel('Cost relative to iLQR')
    xlabel('Trial'), legend('iLQG','Twice the motor std','Location','best'), grid on
    nexttile
    plot(t,[raw.U;filtered.U]','LineWidth',1.1)
    title('C   Sensor standard deviation 0.02'), ylabel('Command (N)')
    xlabel('Time (s)'), legend('Raw iLQR','iLQR + EKF','Location','best'), grid on
    nexttile
    bar(reshape(sensors.failed,3,[])')
    xticks(1:2), xticklabels({'0.02','0.10'}), ylim([0 numel(seeds)])
    title('D   Incomplete trajectories'), ylabel('Failures in 20 trials')
    xlabel('Sensor standard deviation'), legend(sensors.policy(1:3),'Location','best'), grid on
    if nargout==0, disp(summary); disp(sensors); end
end
