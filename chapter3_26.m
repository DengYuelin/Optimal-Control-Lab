function [r,fig] = chapter3_26(visible,source)
    % CHAPTER3_26   One cold start through exploration, mapping and racing.
    % r = chapter3_26(false); disp(r.summary); disp(r.changes)
    % See docs/racing-run.md before using the optional 'live' INI source.
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, source = "bundled"; end
    run = lab.racing.mission_run(source);
    r = lab.racing.mission_score(run);
    r.lesson = 26;
    if nargout==0, disp(r.summary); disp(r.changes); end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    fig = draw(r,visible);
end

function fig = draw(r,visible)
    [fig,ax,c] = lesson_figure(visible,"3.26   From a standing start to autonomous racing",...
        ["A   Explore and verify" "B   Valid lap times" "C   Position error after handoff" ...
         "D   Parked obstacle" "E   Moving car" "F   Recovery after missing scans"]);
    a = r.ticks;
    s = r.summary;
    if ~isempty(r.road)
        g = r.road.grid;
        imagesc(ax(1),g.x,g.y,double(~g.free),'HandleVisibility','off')
        colormap(ax(1),[1 1 1;.85 .89 .92])
        axis(ax(1),'xy','equal')
        plot(ax(1),r.graph.after(:,1),r.graph.after(:,2),'Color',c(1,:),'LineWidth',1.4)
        plot(ax(1),r.road.rows(:,2),r.road.rows(:,3),'Color',c(2,:),'LineWidth',1.4)
        plot(ax(1),0,0,'ko','MarkerSize',7,'HandleVisibility','off')
        xlim(ax(1),[-23 10]), ylim(ax(1),[-3 12])
        legend(ax(1),["First lap" "Racing line"],'Location','southoutside','Orientation','horizontal','Box','off')
        xlabel(ax(1),'x (m)'), ylabel(ax(1),'y (m)')
    end
    bar(ax(2),s.lapS,'FaceColor',c(2,:))
    set(ax(2),'XTick',1:height(s),'XTickLabel',s.lap)
    xtickangle(ax(2),28)
    ylabel(ax(2),'Time (s)')
    plot(ax(3),a.t,100*r.locM,'Color',c(3,:))
    xline(ax(3),r.t(r.gate),':')
    xlabel(ax(3),'Mission time (s)'), ylabel(ax(3),'Position error (cm)')
    for i = 4:min(5,height(s))
        % The finish sample of the previous lap may still contain its car.
        onLap = r.t>s.startS(i) & r.t<=s.endS(i) & isfinite(r.gap);
        first = find(a.t>=s.startS(i) & a.t<s.endS(i) & ...
            ismember(a.action,["pass","follow","brake"]),1);
        if ~any(onLap) || isempty(first), continue; end
        dt = r.t-a.t(first);
        ii = onLap & dt>=-.5 & dt<=4;
        k = a.t>=a.t(first)-.5 & a.t<=min(s.endS(i),a.t(first)+4);
        plot(ax(i),dt(ii),r.gap(ii),'Color',c(3,:),'LineWidth',1.6)
        plot(ax(i),a.t(k)-a.t(first),a.d(k),'Color',c(2,:),'LineWidth',1.6)
        yline(ax(i),0,':','HandleVisibility','off')
        xline(ax(i),0,':','HandleVisibility','off')
        xlim(ax(i),[-.5 4])
        ylim(ax(i),[-.2 max(3.8,ceil(max(r.gap(ii))))])
        xlabel(ax(i),'Time from decision (s)'), ylabel(ax(i),'Distance (m)')
        legend(ax(i),["Clearance" "Left offset"],'Location','southoutside','Orientation','horizontal','Box','off')
    end
    start = find(a.missing,1);
    if isempty(start), return; end
    rel = a.t-a.t(start);
    window = rel>=-.5 & rel<=1.6;
    stairs(ax(6),rel(window),a.target(window),'Color',c(2,:),'LineWidth',1.6)
    plot(ax(6),rel(window),a.v(window),'Color',c(1,:),'LineWidth',1.6)
    xline(ax(6),[0 sum(a.missing)*.04],':','HandleVisibility','off')
    xlabel(ax(6),'Time since first miss (s)'), ylabel(ax(6),'Speed (m/s)')
    legend(ax(6),["Request" "Wheel speed"],'Location','southoutside','Orientation','horizontal','Box','off')
end
