function [results,fig] = chapter02(visible)
    % CHAPTER02   Estimate velocity, then look for a hidden encoder offset.
    % Original experiment 1.2. Lesson 1.3 adds MAP and MMSE in chapter1_03.
    % [results,fig] = chapter02;
    % disp(results(1).scores)
    if nargin < 1, visible = get(groot,'DefaultFigureVisible'); end
    results = lab.examples.partial_sensing();

    %% Compare the estimates to the state of each policy's own cart.
    for j = 1:numel(results)
        [runs,scores] = lab.compare(results(j).problem,results(j).policies,748);
        scores.velocityEstimateRMSE = zeros(numel(runs),1);
        for i = 1:numel(runs)
            e = runs(i).Xfbk(2,:)-runs(i).X(2,:);
            scores.velocityEstimateRMSE(i) = sqrt(mean(e.^2));
        end
        results(j).runs = runs;
        results(j).scores = scores;
        if nargout==0
            disp(results(j).name)
            disp(scores)
        end
    end

    %% Inspect the measurements and the physical trajectories separately.
    fig = figure('Name','Optimal Control Lab | Position sensing','NumberTitle','off',...
        'Color','w','Visible',visible,'Position',[40 45 1060 680]);
    tile = tiledlayout(fig,2,2,'Padding','compact','TileSpacing','compact');
    t = results(1).problem.tseq;
    r = results(1).runs;
    a = results(2).runs;
    c = results(3).runs;
    navy = [0.09 0.20 0.30];
    teal = [0.00 0.46 0.44];
    rust = [0.77 0.28 0.16];
    for j = 1:4
        ax = nexttile(tile);
        hold(ax,'on')
        switch j
            case 1
                plot(ax,t,r(2).Xfbk(2,:)-r(2).X(2,:),'Color',rust,'LineWidth',1.1)
                plot(ax,t,r(3).Xfbk(2,:)-r(3).X(2,:),'Color',teal,'LineWidth',1.7)
                title(ax,'A   Velocity estimation error')
                ylabel(ax,'Estimate minus truth (m/s)')
                labels = ["Difference" "Kalman"];
            case 2
                stairs(ax,t,[r(2).U r(2).U(end)],'Color',rust,'LineWidth',1.1)
                stairs(ax,t,[r(3).U r(3).U(end)],'Color',teal,'LineWidth',1.7)
                title(ax,'B   Same gain, different commands')
                ylabel(ax,'Commanded force (N)')
                labels = ["Difference" "Kalman"];
            case 3
                % Open circles reveal the coincidence of the readings.
                plot(ax,t,a.Z,'Color',navy,'LineWidth',1.25)
                plot(ax,t,c.Z,'o','Color',teal,'MarkerSize',4)
                title(ax,'C   Identical encoder readings')
                ylabel(ax,'Measured position (m)')
                labels = ["Biased encoder" "Displaced cart"];
            case 4
                plot(ax,t,a.X(1,:),'Color',navy,'LineWidth',1.7)
                plot(ax,t,c.X(1,:),'Color',teal,'LineWidth',1.7)
                title(ax,'D   Different physical positions')
                ylabel(ax,'True position (m)')
                labels = ["Biased encoder" "Displaced cart"];
        end
        set(ax,'FontName','Arial','FontSize',10,'Box','off','Color','w',...
            'XColor',navy,'YColor',navy,'YGrid','on','GridAlpha',.13,...
            'TickDir','out','Layer','top')
        xlim(ax,[t(1) t(end)])
        ylim(ax,'padded')
        xlabel(ax,'Time (s)')
        legend(ax,labels,'Location','southoutside','Orientation','horizontal',...
            'Box','off','FontSize',9,'TextColor',navy);
    end
end
