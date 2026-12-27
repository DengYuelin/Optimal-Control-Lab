function fig = plot_results(results,visibility)
    % PLOT_RESULTS   Compare the controllers within each double-integrator case.
    % Read the saved states and commands. Drawing a second time never
    % generates new noise or reruns a controller.
    if nargin < 2, visibility = get(groot,'DefaultFigureVisible'); end
    fig = figure('Name','Optimal Control Lab | Double integrator','NumberTitle','off',...
        'Color','w','Visible',visibility,'Position',[40 45 1220 690]);
    tile = tiledlayout(fig,2,3,'Padding','compact','TileSpacing','compact');
    navy = [0.09 0.20 0.30];
    teal = [0.00 0.46 0.44];
    rust = [0.77 0.28 0.16];
    gray = [0.44 0.50 0.57];
    headings = {'A   Regulation','B   Terminal penalty','C   Trajectory tracking',...
                'D   Constant force','E   Random force','F   Sensor noise'};

    for j = 1:6
        problem = results(j).problem(1);
        t = problem.tseq;
        run = results(j).runs;
        ax = nexttile(tile);
        hold(ax,'on')
        quantity = 'Position (m)';
        switch j
            case 1
                % The two feedback gains give very similar trajectories.
                % Sparse circles keep the discrete solution visible.
                plot(ax,t,run(1).X(1,:),':','Color',gray,'LineWidth',1.8)
                plot(ax,t,run(2).X(1,:),'-','Color',rust,'LineWidth',1.7)
                marked_line(ax,t,run(3).X(1,:),navy)
            case {2,4}
                plot(ax,t,run(1).X(1,:),'--','Color',navy,'LineWidth',1.6)
                plot(ax,t,run(2).X(1,:),'-','Color',teal,'LineWidth',1.9)
                if j == 4
                    % Locate the first interval when the plant receives
                    % an extra push. The controller never sees this signal.
                    k = find(abs(run(1).applied-run(1).U)>1e-10,1);
                    if ~isempty(k)
                        xline(ax,t(k),':','Push starts','Color',gray,...
                            'LabelOrientation','horizontal','FontSize',9,...
                            'HandleVisibility','off');
                    end
                end
            case 3
                % Keep the reference visible through the open circles
                % where feedforward makes tracking exact.
                plot(ax,t,problem.Xref(1,:),'-','Color',navy,'LineWidth',1.8)
                plot(ax,t,run(1).X(1,:),'--','Color',rust,'LineWidth',1.6)
                marked_line(ax,t,run(2).X(1,:),teal)
            case 5
                % Velocity responds immediately to each random force.
                % Use the true state for both error traces.
                quantity = 'Velocity error (m/s)';
                plot(ax,t,run(1).X(2,:)-problem.Xref(2,:),'--',...
                    'Color',navy,'LineWidth',1.6)
                plot(ax,t,run(2).X(2,:)-problem.Xref(2,:),'-',...
                    'Color',teal,'LineWidth',1.3)
            case 6
                % Each force is held for one interval. Repeat its last
                % value only for drawing the step up to the final time.
                quantity = 'Commanded force (N)';
                colors = [navy;rust;teal];
                styles = {'--','-','-'};
                widths = [1.5 0.9 1.7];
                for i = 1:3
                    u = run(i).U;
                    stairs(ax,t,[u u(end)],styles{i},'Color',colors(i,:),...
                        'LineWidth',widths(i))
                end
        end

        set(ax,'FontName','Arial','FontSize',10,'Box','off','Color','w',...
            'XColor',navy,'YColor',navy,'YGrid','on','GridAlpha',.13,...
            'TickDir','out','Layer','top')
        xlim(ax,[t(1) t(end)])
        ylim(ax,'padded')
        if j==4
            bounds = ylim(ax);
            ylim(ax,[bounds(1) bounds(2)+0.12*diff(bounds)])
        end
        xlabel(ax,'Time (s)')
        ylabel(ax,quantity)
        title(ax,headings{j},'FontSize',12,'Color',navy)
        labels = string({run.name});
        if j == 3
            names = ["Reference" labels];
        else
            names = labels;
        end
        key = legend(ax,names,'Location','southoutside','Orientation','horizontal',...
            'Box','off','FontSize',9,'TextColor',navy,'Interpreter','none');
        if isprop(key,'IconColumnWidth'), key.IconColumnWidth = 19; end
    end
end

function marked_line(ax,t,y,color)
    % The markers identify samples on a continuous trace, even when two
    % curves coincide. The whole time grid still determines the line.
    index = unique(round(linspace(1,numel(t),15)));
    plot(ax,t,y,'--o','Color',color,'LineWidth',1.35,...
        'MarkerIndices',index,'MarkerSize',4.8,'MarkerFaceColor','none')
end
