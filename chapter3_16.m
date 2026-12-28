function [r,fig] = chapter3_16(visible,folder)
    % CHAPTER3_16   A short path, a low-curvature path and one speed target.
    % r = chapter3_16(false); disp(r.summary); disp(r.model)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = ''; end
    b = lab.racing.plan_cases("lines");
    r.lesson = 16;
    r.lines = b.lines;
    r.ini = lab.racing.planning_runs(b,"lines",folder);
    summary = cell(3,1);
    model = cell(3,1);
    r.replayMax = zeros(3,1);
    for i = 1:3
        trial = b.cases(i);
        r.routes{i} = trial.packet.rows;
        a = r.routes{i};
        p = trial.tracker.p;
        r.estimate{i} = lab.racing.follow_route(trial.tracker,b.grid,trial.initial);
        r.clearance{i} = lab.racing.body_gap(b.grid,a(1:end-1,2:4),.08);
        y = r.ini{i};
        r.replayMax(i) = y.replay;
        demand = a(1:end-1,11);
        summary{i} = table(trial.id,a(end,1),max(abs(a(:,5))),max(abs(demand)),...
            sum(demand<p.steer(1) | demand>p.steer(2)),min(r.clearance{i}),...
            y.status,y.t(end),y.rmsCm,y.peakCm,y.sat,'VariableNames',...
            {'line','lengthM','peakKappa','wheelRad','overLimit','gapM','status','seconds','rmsCm','peakCm','sat'});
        u = r.estimate{i};
        model{i} = table(trial.id,u.status,u.t(end),u.rmsCm,u.peakCm,u.sat,u.rate,...
            'VariableNames',{'line','status','seconds','rmsCm','peakCm','sat','slewSteps'});
    end
    r.summary = vertcat(summary{:});
    r.model = vertcat(model{:});
    [~,r.focus] = max(abs(r.routes{2}(:,5)));
    if nargout==0, disp(r.summary); disp(r.model); end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    [fig,ax,c] = lesson_figure(visible,"3.16   Same speed target, different lines",...
        ["A   Lines on the learned track" "B   The sharpest corner" "C   Required steering" ...
         "D   Length per lap" "E   Tracking error in INI" "F   Saturated steering commands"]);
    colors = c([3 1 2],:);
    labels = ["Center" "Short" "Low curvature"];
    for j = 1:2
        imagesc(ax(j),b.grid.x,b.grid.y,double(~b.grid.free))
        colormap(ax(j),[1 1 1;.90 .92 .94])
        set(ax(j),'YDir','normal','YGrid','off')
        axis(ax(j),'equal')
        for i = 1:3
            a = r.routes{i};
            plot(ax(j),a(:,2),a(:,3),'Color',colors(i,:),'LineWidth',1.5)
        end
        xlabel(ax(j),'x (m)'), ylabel(ax(j),'y (m)')
    end
    xy = r.routes{1}(:,2:3);
    xlim(ax(1),[min(xy(:,1))-2 max(xy(:,1))+2])
    ylim(ax(1),[min(xy(:,2))-2 max(xy(:,2))+2])
    legend(ax(1),labels,'Location','southoutside','Orientation','horizontal','Box','off')
    point = r.routes{2}(r.focus,2:3);
    xlim(ax(2),point(1)+[-1.6 1.6]), ylim(ax(2),point(2)+[-1.35 1.35])
    plot(ax(2),r.ini{2}.X(:,1),r.ini{2}.X(:,2),'k--','LineWidth',1.3)
    title(ax(2),'B   Short line vs. driven (dashed)')
    id = max(1,r.focus-19):min(size(xy,1),r.focus+19);
    for i = 1:3
        plot(ax(3),id,r.routes{i}(id,11),'Color',colors(i,:),'LineWidth',1.6)
    end
    yline(ax(3),p.steer,':','Color',c(3,:))
    xlabel(ax(3),'Baseline vertex'), ylabel(ax(3),'Wheel angle (rad)')
    metric = [r.summary.lengthM r.summary.peakCm r.summary.sat];
    units = ["Length (m)" "Peak lateral error (cm)" "Control ticks"];
    for i = 1:3
        a = ax(i+3);
        val = metric(:,i);
        bar(a,val,.6,'FaceColor','flat','CData',colors)
        ylim(a,[0 max(val)*1.18])
        set(a,'XTick',1:3,'XTickLabel',["Center" "Short" "Smooth"])
        ylabel(a,units(i))
        fmt = "%.2f";
        if i==3, fmt = "%d"; end
        text(a,1:3,val+.05*max(val),compose(fmt,val),'HorizontalAlignment','center')
    end
end
