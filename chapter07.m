function [results,fig] = chapter07(visible)
    % CHAPTER07   One training seed and twenty unseen execution seeds.
    % Original experiment 1.7. Lesson 1.11 separates GP mean and variance.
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
    colororder(fig,[0.09 0.20 0.30;0 0.46 0.44;0.77 0.28 0.16])
    ax = nexttile(layout);
    rounds = 0:numel(results.known)-1;
    J = b.summary.meanJ(2:1+numel(rounds));
    plot(ax,rounds,J,'o-','LineWidth',1.6)
    yline(b.summary.meanJ(end),'--')
    legend('GP-iLQG','Known plant','Location','southoutside','Orientation','horizontal','Box','off')
    xlabel('Training rollouts'), ylabel('Mean executed cost')
    title('A   Calibrated motor, 20 held-out trials'), xticks(rounds)
    ax = nexttile(layout);
    cost = reshape(trials.J,[],4);
    plot(ax,1:size(cost,1),cost(:,2)-cost(:,1),'o-','LineWidth',1.3,'MarkerSize',4)
    yline(0,'--')
    xlabel('Matched trial'), ylabel('Learned minus calibrated cost')
    title('B   Two full training histories, seed 748')
    c = results.curve;
    ax = nexttile(layout);
    drawCurve(ax,c.force,1000*[c.trueStd c.learnedStd c.pooledStd])
    ylabel('Standard deviation (mm/s)')
    title('C   Cart velocity noise')
    ax = nexttile(layout);
    drawCurve(ax,c.force,[c.trueCorr c.learnedCorr c.pooledCorr])
    ylabel('Correlation'), ylim([-0.05 1.05])
    title('D   Cart and pole velocity noise')
    set(findall(fig,'Type','axes'),'Box','off','TickDir','out','YGrid','on','GridAlpha',0.15)
    if nargout==0, disp(b.summary); disp(summary); disp(calibration); end
end

function drawCurve(ax,force,Y)
    plot(ax,force,Y(:,1),'LineWidth',1.6)
    hold(ax,'on')
    plot(ax,force,Y(:,2),'--o','LineWidth',1.4,'MarkerIndices',1:12:numel(force),'MarkerSize',4)
    plot(ax,force,Y(:,3),':','LineWidth',1.8)
    xlabel('Command magnitude (N)'), xlim([0 16])
    legend(ax,'Simulator','Learned','Pooled','Location','southoutside',...
        'Orientation','horizontal','Box','off')
end
