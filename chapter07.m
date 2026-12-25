function [results,fig] = chapter07(visible)
    % CHAPTER07   One training seed and twenty unseen execution seeds.
    % Use lab.cartpole.run_noise_experiments() to repeat all ten fits.
    if nargin<1, visible=get(groot,'DefaultFigureVisible'); end
    [summary,calibration,trials,results,learning] = ...
        lab.cartpole.run_noise_experiments('',748,12001:12020);
    results.summary = summary;
    results.calibration = calibration;
    results.trials = trials;
    results.learning = learning;

    %% Evaluate the entire known-noise history against its own held-out set
    p = lab.cartpole.reference();
    b = lab.cartpole.baseline(p,results.known);
    results.baseline = b;

    %% Compare dynamics learning and covariance calibration
    fig = figure('Name','Learning from rollouts','Visible',visible,...
        'Color','w','Position',[90 90 1100 700]);
    layout = tiledlayout(fig,2,2,'Padding','compact','TileSpacing','compact');
    title(layout,'GP-iLQG with a calibrated motor and with learned process noise')
    nexttile
    rounds = 0:numel(results.known)-1;
    J = b.summary.meanJ(2:1+numel(rounds));
    plot(rounds,J,'o-','LineWidth',1.6), hold on
    yline(b.summary.meanJ(end),'--','Known plant')
    xlabel('Training rollouts'), ylabel('Mean executed cost')
    title('A   Calibrated motor, 20 held-out trials'), xticks(rounds), grid on
    nexttile
    cost = reshape(trials.J,[],4);
    plot(1:size(cost,1),cost(:,2)-cost(:,1),'o-','LineWidth',1.1,'MarkerSize',4)
    yline(0,'--'), grid on
    xlabel('Matched trial'), ylabel('Learned minus calibrated cost')
    title('B   Two full training histories, seed 748')
    c = results.curve;
    nexttile
    plot(c.force,1000*[c.trueStd c.learnedStd c.pooledStd],'LineWidth',1.5)
    legend('Simulator','Learned','Pooled','Location','best')
    xlabel('Command magnitude (N)'), ylabel('Standard deviation (mm/s)')
    title('C   Cart velocity noise'), grid on
    nexttile
    plot(c.force,[c.trueCorr c.learnedCorr c.pooledCorr],'LineWidth',1.5)
    xlabel('Command magnitude (N)'), ylabel('Correlation'), grid on
    title('D   Cart and pole velocity noise')
    if nargout==0, disp(b.summary); disp(summary); disp(calibration); end
end
