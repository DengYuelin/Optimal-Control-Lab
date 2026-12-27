function [results,fig] = chapter04(visible)
    % CHAPTER04   Can we find a swing from zero torque without a reference?
    % Original experiment 1.4. See chapter1_06 for gradients and chapter1_07 for trials.
    if nargin < 1, visible = get(groot,'DefaultFigureVisible'); end
    results = lab.examples.pendulum_planning();
    t = results.problem.tseq;
    plans = [results.iLQR results.DDP];

    fig = figure('Name','Optimal Control Lab | Trajectory optimization','NumberTitle','off',...
        'Color','w','Visible',visible,'Position',[40 45 1050 680]);
    tile = tiledlayout(fig,2,2,'Padding','compact','TileSpacing','compact');
    colors = [0.09 0.20 0.30; 0.77 0.28 0.16];
    styles = {'-','--o'};
    headings = {'A   Nonlinear rollout cost','B   Accepted step sizes',...
                'C   Optimized swing','D   Commanded torque'};
    units = {'Cost J','Step size','Angle (rad)','Torque (N m)'};

    for j = 1:4
        ax = nexttile(tile);
        hold(ax,'on')
        for i = 1:2
            info = plans(i).info;
            switch j
                case 1
                    x = 0:numel(info.alpha);
                    y = info.cost;
                case 2
                    x = 1:numel(info.alpha);
                    y = info.alpha;
                case 3
                    x = t;
                    y = plans(i).X(1,:);
                case 4
                    x = t;
                    y = [plans(i).U plans(i).U(end)];
            end
            if j==4
                % Expand the held inputs before choosing marker locations.
                [x,y] = stairs(x,y);
            end
            line = plot(ax,x,y,styles{i},'LineWidth',1.6,'Color',colors(i,:));
            if i==2
                line.MarkerSize = 4;
                line.MarkerIndices = 1:max(1,floor(numel(x)/14)):numel(x);
            end
        end
        if j==3
            yline(ax,pi,':','Upright','LabelHorizontalAlignment','left',...
                'HandleVisibility','off');
        end
        if j<=2
            xlabel(ax,'Accepted update')
        else
            xlabel(ax,'Time (s)')
        end
        ylabel(ax,units{j})
        title(ax,headings{j})
        ylim(ax,'padded')
        set(ax,'Box','off','TickDir','out','YGrid','on','GridAlpha',0.15)
        legend(ax,["iLQR","DDP"],'Location','southoutside',...
            'Orientation','horizontal','Box','off');
    end
end
