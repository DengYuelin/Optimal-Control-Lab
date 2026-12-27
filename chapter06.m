function [results,fig] = chapter06(visible)
    % CHAPTER06   Does the controller need to know how the motor scatters?
    if nargin<1, visible=get(groot,'DefaultFigureVisible'); end
    p = lab.cartpole.reference();
    % Original experiment 1.6. Lesson 1.10 also tests raw iLQG feedback.
    results = cartpole_noise(p,false);
    plans = results.plans;
    summary = results.summary;
    trials = results.trials;
    sensors = results.sensors;
    raw = results.raw;
    filtered = results.filtered;
    seeds = unique(trials.seed);

    %% Keep the two sources of noise separate in the plots
    fig = figure('Name','Stochastic planning and estimation','Visible',visible,...
        'Color','w','Position',[90 90 1080 650]);
    layout = tiledlayout(fig,2,2,'Padding','compact','TileSpacing','compact');
    colors = [0.09 0.20 0.30;0 0.46 0.44;0.77 0.28 0.16];
    colororder(fig,colors)
    ax = nexttile(layout);
    t = p.tseq(1:end-1);
    plot(ax,t,plans(3).U-plans(1).U,'-',t,plans(4).U-plans(1).U,'--','LineWidth',1.5)
    xlim([0 8])
    title('A   Nominal force change from iLQR'), ylabel('Force difference (N)'), xlabel('Time (s)')
    key = ["Calibrated","Twice the motor std"];
    style(ax,key)
    ax = nexttile(layout);
    cost = reshape(trials.J,numel(seeds),[]);
    plot(ax,seeds-9000,cost(:,[3 4])-cost(:,1),'.-','MarkerSize',13,'LineWidth',1.25)
    yline(0,'--','HandleVisibility','off')
    title('B   Matched process draws'), ylabel('Cost difference from iLQR')
    xlabel('Trial')
    style(ax,key)
    ax = nexttile(layout);
    plot(ax,t,[raw.U;filtered.U]','LineWidth',1.1)
    title('C   Sensor standard deviation 0.02'), ylabel('Command (N)')
    xlabel('Time (s)')
    style(ax,["Raw iLQR","iLQR + EKF"])
    ax = nexttile(layout);
    bar(ax,reshape(sensors.failed,3,[])','EdgeColor','none')
    xticks(1:2), xticklabels({'0.02','0.10'}), ylim([0 numel(seeds)])
    title('D   Incomplete trajectories'), ylabel('Failures in 20 trials')
    xlabel('Sensor standard deviation')
    style(ax,sensors.policy(1:3))
    if nargout==0, disp(summary); disp(sensors); end
end

function style(ax,names)
    set(ax,'Box','off','TickDir','out','YGrid','on','GridAlpha',0.15)
    legend(ax,names,'Location','southoutside','Orientation','horizontal','Box','off')
end
