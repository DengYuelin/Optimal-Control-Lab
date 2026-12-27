function fig = plot_noise_learning(curve,visibility)
    % PLOT_NOISE_LEARNING   Compare one-step process covariance estimates.
    % Each row is a query at the same force for all three models. The
    % simulator curve is available only for scoring, after training ends.
    if nargin < 2, visibility = get(groot,'DefaultFigureVisible'); end
    fig = figure('Name','Learning process noise','Visible',visibility,...
        'Color','w','Units','inches','Position',[1 1 6.5 2.75]);
    tile = tiledlayout(fig,1,2,'Padding','compact','TileSpacing','compact');
    navy = [0.09 0.20 0.30]; teal = [0 .49 .47]; red = [.79 .28 .17];

    % Use mm/s for legible ticks. Correlation uses the cart velocity and
    % pole angular velocity errors, so it has no units. Keep the zero-force
    % query on both axes to show the additive noise floor.
    speed = 1000*[curve.trueStd curve.learnedStd curve.pooledStd];
    corr = [curve.trueCorr curve.learnedCorr curve.pooledCorr];
    panels = {speed,corr};
    names = {'A   Cart velocity noise','B   Cart and pole velocity noise'};
    labels = {'Standard deviation (mm/s)','Correlation'};
    marks = unique(round(linspace(1,height(curve),13)));
    for j = 1:2
        ax = nexttile(tile);
        hold(ax,'on')
        y = panels{j};
        % Draw the constant estimate first so it never hides the two
        % nearly coincident curves at large commands.
        pooled = plot(ax,curve.force,y(:,3),':','Color',red,'LineWidth',1.7);
        truth = plot(ax,curve.force,y(:,1),'-','Color',navy,'LineWidth',1.4);
        learned = plot(ax,curve.force,y(:,2),'--o','Color',teal,...
            'LineWidth',1.2,'MarkerIndices',marks,'MarkerSize',3.8,...
            'MarkerFaceColor','w');
        set(ax,'FontName','Arial','FontSize',9,'XColor',navy,'YColor',navy,...
            'Color','w','Box','off','TickDir','out','YGrid','on','GridAlpha',.13)
        xlim(ax,[0 16]); xticks(ax,0:4:16)
        xlabel(ax,'Command magnitude (N)')
        ylabel(ax,labels{j})
        title(ax,names{j},'Color',navy,'FontSize',10,'FontWeight','bold')
        if j == 1
            ylim(ax,[0 1.09*max(speed,[],'all')])
            key = legend(ax,[truth learned pooled],...
                {'Simulator','Learned covariance','Pooled covariance'},...
                'Orientation','horizontal','Box','off','FontSize',9,'TextColor',navy);
            key.Layout.Tile = 'south';
        else
            % Allow a slightly negative estimate near zero, and leave
            % space above one so the markers at high correlation are clear.
            ylim(ax,[min(0,min(corr,[],'all'))-0.06 1.06])
        end
    end
end
