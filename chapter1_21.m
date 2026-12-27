function [r,fig] = chapter1_21(visible)
    % CHAPTER1_21   Keep the 3-D path, replace a clock with progress.
    % [r,fig] = chapter1_21(); disp(r.summary)
    % r.audit.time(k) corresponds to X(:,k+1), after applying command k.
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    c = lab.flight.mission();
    c.clock = 4;
    wind = repelem([0;1.7;2],3);
    objective = repmat(["Clock";"MPCC 3";"MPCC 6"],3,1);
    for i = 1:numel(wind)
        cfg = c;
        cfg.wind = wind(i);
        if objective(i)=="Clock", cfg.mode = "clock"; end
        if objective(i)=="MPCC 3", cfg.advance = 3; end
        runs(i) = lab.flight.run(cfg); %#ok<AGROW>
    end
    summary = table(wind,objective,[runs.duration]',[runs.peak]',[runs.effort]',...
        [runs.empty]',[runs.valid]','VariableNames',{'wind','objective','seconds',...
        'maxDistance','effort','emptySets','valid'});
    r = struct('summary',summary,'runs',runs,'settings',c);
    audit = c;
    audit.mode = "clock";
    audit.wind = wind(7);
    r.audit = lab.flight.diagnose(runs(7),audit);
    if nargout==0, disp(summary); disp(r.audit.horizons); end

    [fig,ax,colors] = lesson_figure(visible,"1.21   A fixed clock or a reward for progress?",...
        ["A   Horizontal view, wind scale 1.7" "B   Measured progress and the 4 s clock" ...
         "C   Speed at the same point on the path" "D   Does the flight stay in the tube?"]);
    p = lab.flight.path(linspace(0,1,301));
    plot(ax(1),p(1,:),p(2,:),':','Color',[.41 .47 .53],'LineWidth',1.5,'HandleVisibility','off')
    t = 0:0.025:5;
    plot(ax(2),t,lab.flight.schedule(t,c.clock),':','Color',[.41 .47 .53],'LineWidth',1.5)
    names = ["Clock tracker" "MPCC 6"];
    for j = [4 6]
        color = colors(j-3,:);
        a = runs(j);
        plot(ax(1),a.X(1,:),a.X(2,:),'LineWidth',1.7,'Color',color)
        plot(ax(2),a.t,a.s,'LineWidth',1.7,'Color',color)
        plot(ax(3),a.s,vecnorm(a.X(4:6,:)),'LineWidth',1.7,'Color',color)
    end
    xlabel(ax(1),'World x (m)'), ylabel(ax(1),'World y (m)')
    xlabel(ax(2),'Time (s)'), ylabel(ax(2),'Projected progress')
    xlabel(ax(3),'Projected progress'), ylabel(ax(3),'Speed (m/s)')
    bar(ax(4),reshape([runs.peak],3,[])','EdgeColor','none')
    set(ax(4),'XTick',1:3,'XTickLabel',["0" "1.7" "2.0"])
    ylim(ax(4),[0 0.46])
    yline(ax(4),c.radius,'--','Radius','HandleVisibility','off','LineWidth',1.2,...
        'LabelHorizontalAlignment','left')
    xlabel(ax(4),'Wind scale'), ylabel(ax(4),'Max distance to curve (m)')
    labels = {names,["Clock" names],names,objective(1:3)};
    for i = 1:4
        legend(ax(i),labels{i},'Location','southoutside','Orientation','horizontal',...
            'Box','off','FontSize',9)
    end
end
