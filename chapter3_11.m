function [r,fig] = chapter3_11(visible,folder)
    % CHAPTER3_11   Choose a local arc and compare fixed versus visibility-limited speed.
    % r = chapter3_11(false); disp(r.summary); disp(r.replayMax)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2 || strlength(string(folder))==0
        folder = fullfile(fileparts(mfilename('fullpath')),'data','RCA2','explore');
    end
    p = lab.racing.sim1_parameters();
    [z,scan] = lab.racing.explore_log(folder);
    r.lesson = 11;
    n = numel(scan.t)-1;
    % Reconstruct every decision from scans, rear-wheel speed and the PREVIOUS
    % command. No station or scoring pose enters this replay.
    velocity = z.omegaRear(1:4:end-1)*p.wheelRadius;
    held = z.deltaApplied(1:4:end-1);
    prev = [0;held(1:end-1)];
    assert(numel(prev)==n && max(abs(z.deltaApplied(1:end-1)-...
        repelem(held,4)))<1e-8,'lab:Explore','Expected 40 ms command holds.')
    r.replay = zeros(n,6);
    for j = 1:n
        r.replay(j,:) = lab.racing.explore_step(scan.range(j,:)',velocity(j),prev(j));
    end
    % Only the judge uses the station of the archived 2.20 baseline.
    root = fileparts(mfilename('fullpath'));
    route = readmatrix(fullfile(root,'data','RCA2','advanced','lap.csv'));
    r.lapLength = route(end,1);
    names = ["center";"slow";"noBearing";"fixed";"explore"];
    cruise = [1.6;1.6;2.6;2.6;2.6];
    rows = cell(numel(names),1);
    for i = 1:numel(names)
        mode = names(i);
        d = readtable(fullfile(folder,mode+".csv"));
        ids = (1:height(d)-1)';
        assert(isequal(string(d.Properties.VariableNames),...
            ["t","v","steer","acc","wanted","sight","cap","ref","station","ey","contact"]) && ...
            ~isempty(ids) && all(isfinite(d{ids,:}),'all') && all(isnan(d{end,3:8})) && ...
            all(isfinite(d{end,[1 2 9:11]})) && max(abs(d.t(ids)-p.Ts*(ids-1)))<1e-8 && ...
            d.t(end)>d.t(end-1) && d.t(end)-d.t(end-1)<=p.Ts+1e-8 && ...
            all(d.contact(ids)==0),'lab:Explore','Invalid decision log.')
        cap = sqrt(.4^2+4*max(0,d.sight(ids)-.35))-.4;
        ref = cruise(i)*ones(size(ids));
        if mode=="explore" || mode=="noBearing", ref = min(cap,ref); end
        expected = [.4*[0;d.steer(1:end-2)]+.6*d.wanted(ids) min(3,max(-4,6*(ref-d.v(ids)))) cap ref];
        assert(max(abs(expected-d{ids,[3 4 7 8]}),[],'all')<1e-8,'lab:Explore','Command update disagrees.')
        d.margin = d.sight-.35-.20*d.v-d.v.^2/4;
        r.runs.(mode) = d;
        k = find(d.station>=r.lapLength,1);
        lapS = NaN;
        if ~isempty(k), lapS = d.t(k); end
        bend = d.t>=2 & d.t<=6;
        rows{i} = table(mode,cruise(i),lapS,d.station(end),logical(d.contact(end)),...
            min(d.margin(bend)),min(d.margin(ids)),sum(d.margin(ids)<0),...
            'VariableNames',{'mode','cruise','lapS','stationM','contact','bendMinM','minM','negativeTicks'});
    end
    r.summary = vertcat(rows{:});
    a = r.runs.explore;
    b = r.runs.fixed;
    assert(height(a)==n+1 && max(abs(scan.t-a.t))<1e-8 && max(abs(a.v(1:n)-velocity))<1e-8,...
        'lab:Explore','Rear-wheel speed and decision tapes disagree.')
    r.replayMax = max(abs(r.replay-a{1:n,3:8}),[],1);
    assert(all(r.replayMax<1e-8),'lab:Explore','C++ and MATLAB decisions disagree.')
    r.first = find(a.ref<2.6-1e-8,1);
    assert(max(abs(a{1:r.first,[1:3 5 6]}-b{1:r.first,[1:3 5 6]}),[],'all')<1e-8,...
        'lab:Explore','Fixed and capped runs should share the approach.')
    [~,r.focus] = min(a.margin(1:n));
    [~,r.arc] = lab.racing.explore_step(scan.range(r.focus,:)',velocity(r.focus),prev(r.focus));
    if nargout==0, disp(r.summary), disp(r.replayMax), end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    fig = draw(r,visible);
end

function fig = draw(r,visible)
    [fig,ax,c] = lesson_figure(visible,"3.11   The first lap without a map",...
        [compose("A   Local arcs at %.2f s",r.runs.explore.t(r.focus)) "B   Scores for 41 arcs" ...
         "C   Finding the first exit" "D   Same approach, different speeds" ...
         "E   Stopping margin in the first bend" "F   Progress for scoring only"]);
    a = r.runs.explore;
    b = r.runs.fixed;
    arc = r.arc;
    plot(ax(1),arc.hits(:,1),arc.hits(:,2),'.','MarkerSize',10,'Color',c(3,:))
    for j = 1:2:numel(arc.angle)
        plot(ax(1),[0;arc.x(arc.valid(:,j),j)],[0;arc.y(arc.valid(:,j),j)],'Color',[.74 .79 .85])
    end
    j = arc.id;
    keep = arc.valid(:,j);
    plot(ax(1),[0;arc.x(keep,j)],[0;arc.y(keep,j)],'Color',c(1,:),'LineWidth',2.8)
    plot(ax(1),0,0,'ko','MarkerFaceColor','w')
    axis(ax(1),'equal'), xlim(ax(1),[-.6 2.4]), ylim(ax(1),[-1.1 2])
    xlabel(ax(1),'Forward (m)'), ylabel(ax(1),'Left (m)')
    plot(ax(2),arc.angle,arc.score,'o-','Color',c(3,:),'MarkerSize',3)
    plot(ax(2),arc.angle(j),arc.score(j),'o','Color',c(1,:),'MarkerFaceColor',c(1,:))
    xline(ax(2),arc.bearing,':','Bearing target','LabelVerticalAlignment','bottom')
    xlim(ax(2),[-.42 .45])
    xlabel(ax(2),'Wheel angle (rad)'), ylabel(ax(2),'Arc score')
    for name = ["noBearing","explore"]
        d = r.runs.(name);
        plot(ax(3),d.t,d.station,'LineWidth',1.8)
    end
    xlim(ax(3),[2 10]), ylim(ax(3),[2 20])
    xlabel(ax(3),'Time (s)'), ylabel(ax(3),'Station (m)')
    legend(ax(3),["No bearing term" "With bearing"],'Location','northwest','Box','off')
    plot(ax(4),b.t,b.v,'Color',c(1,:),'LineWidth',1.8)
    plot(ax(4),a.t,a.v,'Color',c(2,:),'LineWidth',1.8)
    stairs(ax(4),a.t,a.ref,'--','Color',c(3,:),'LineWidth',1)
    xlim(ax(4),[3.6 5.2]), ylim(ax(4),[1.9 2.7])
    xlabel(ax(4),'Time (s)'), ylabel(ax(4),'Speed (m/s)')
    legend(ax(4),["Fixed" "Capped" "Capped target"],'Location','southoutside','Orientation','horizontal','Box','off')
    plot(ax(5),b.t,b.margin,'Color',c(1,:),'LineWidth',1.8)
    plot(ax(5),a.t,a.margin,'Color',c(2,:),'LineWidth',1.8)
    yline(ax(5),0,':','Color',c(3,:))
    xlim(ax(5),[3.6 5.2])
    xlabel(ax(5),'Time (s)'), ylabel(ax(5),'Sight minus stop budget (m)')
    legend(ax(5),["Fixed" "Capped"],'Location','southoutside','Orientation','horizontal','Box','off')
    for name = ["fixed","explore","center","slow"]
        d = r.runs.(name);
        plot(ax(6),d.t,d.station,'LineWidth',1.6)
    end
    yline(ax(6),r.lapLength,':','One lap','LabelHorizontalAlignment','left')
    xlabel(ax(6),'Time (s)'), ylabel(ax(6),'Station (m)')
    legend(ax(6),["Fixed" "Capped" "Center" "Slow"],'Location','southoutside','Orientation','horizontal','Box','off')
end
