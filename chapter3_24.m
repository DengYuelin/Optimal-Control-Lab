function [r,fig] = chapter3_24(visible)
    % CHAPTER3_24   Follow, commit once or reconsider a pass with every scan.
    % r = chapter3_24(false); disp(r.summary); disp(r.decision)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    road = lab.racing.traffic_road();
    r.lesson = 24;
    scene = ["slow" "shift" "narrow"];
    rule = ["guard" "commit" "roll"];
    r.runs = cell(9,1);
    rows = cell(9,1);
    for j = 1:9
        a = lab.racing.traffic_run(scene(ceil(j/3)),rule(mod(j-1,3)+1));
        u = a.ticks;
        [s,d] = lab.racing.traffic_project(road,a.X(:,1:2));
        [lead,side] = lab.racing.traffic_project(road,a.leader(:,1:2));
        a.ahead = mod(s-lead+road.L/2,road.L)-road.L/2;
        a.d = d;
        a.side = side;
        r.runs{j} = a;
        result = "follow";
        if a.status=="contact"
            result = "contact";
        elseif a.ahead(end)>road.p.length && abs(d(end))<.10
            result = "passed";
        elseif any(u.action=="abort")
            result = "abort";
        elseif any(u.action=="pass")
            result = "incomplete";
        end
        rows{j} = table(a.scene,a.mode,result,first(u,u.action=="abort"),...
            first(u,u.merge>0 & a.mode=="roll"),min(a.gap),min(a.wall),...
            a.ahead(end),max(abs(u.d-u.refD)),a.t(end),'VariableNames',...
            {'scene','rule','result','abortS','mergeOKS','gapM','wallM','aheadM','peakM','endS'});
    end
    r.summary = vertcat(rows{:});
    u = r.runs{6}.ticks;
    k = find(u.action=="abort",1);
    if isempty(k), k = height(u); end
    r.decision = u(max(1,k-3):k,{'t','d','refD','passGap','exitGap','acc','appliedAcc','action'});
    if nargout==0, disp(r.summary); disp(r.decision); end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    fig = draw(r,visible);
end

function t = first(u,condition)
    i = find(condition,1);
    if isempty(i), t = NaN; else, t = u.t(i); end
end

function fig = draw(r,visible)
    [fig,ax,c] = lesson_figure(visible,"3.24   Passing a moving car on the learned track",...
        ["A   Who is ahead?" "B   Returning after a pass" "C   Narrow corridor" ...
         "D   Lead car moves left" "E   Is there time to retreat?" "F   Actual separation during the cut-in"]);
    for i = [1 3]
        a = r.runs{i};
        plot(ax(1),a.t,a.ahead,'Color',c(i,:),'LineWidth',1.8)
    end
    yline(ax(1),.41,':','HandleVisibility','off')
    legend(ax(1),["Follow" "Recheck"],'Location','northwest','Box','off')
    a = r.runs{3};
    plot(ax(2),a.ticks.t,a.ticks.refD,'--','LineWidth',1.5)
    plot(ax(2),a.t,a.d,'LineWidth',1.8)
    if isfinite(r.summary.mergeOKS(3))
        xline(ax(2),r.summary.mergeOKS(3),':','Return allowed','LabelVerticalAlignment','bottom')
    end
    legend(ax(2),["Reference" "Ego"],'Location','east','Box','off')
    n = r.runs{9};
    plot(ax(3),a.ticks.t,a.ticks.refD,'--','LineWidth',1.6)
    plot(ax(3),n.t,n.d,'LineWidth',1.8)
    yline(ax(3),[-.31 .31],':','HandleVisibility','off')
    legend(ax(3),["Passing path" "Ego"],'Location','southeast','Box','off')
    b = r.runs{6};
    m = r.runs{5};
    plot(ax(4),b.t,b.side,':','LineWidth',2,'Color',c(3,:))
    plot(ax(4),m.t,m.d,'--','Color',c(1,:),'LineWidth',1.6)
    plot(ax(4),b.t,b.d,'Color',c(2,:),'LineWidth',1.8)
    legend(ax(4),["Leader" "Commit" "Recheck"],'Location','east','Box','off')
    t = b.ticks;
    plot(ax(5),t.t,t.passGap,'Color',c(1,:),'LineWidth',1.8)
    plot(ax(5),t.t,t.exitGap,'Color',c(2,:),'LineWidth',1.8)
    yline(ax(5),0,':','HandleVisibility','off')
    if isfinite(r.summary.abortS(6))
        xline(ax(5),r.summary.abortS(6),'--','Abort','LabelVerticalAlignment','middle','HandleVisibility','off')
        xlim(ax(5),[0 r.summary.abortS(6)+.10])
    end
    legend(ax(5),["Pass" "Stop behind"],'Box','off')
    for i = 4:6
        a = r.runs{i};
        plot(ax(6),a.t,a.gap,'LineWidth',1.8,'Color',c(mod(i-2,3)+1,:))
    end
    plot(ax(6),m.t(end),m.gap(end),'x','MarkerSize',10,'Color',c(1,:),'HandleVisibility','off')
    legend(ax(6),["Follow" "Commit" "Recheck"],'Box','off')
    for j = 1:6
        set(ax(j).Legend,'Location','southoutside','Orientation','horizontal')
    end
    labels = ["Ego minus leader station" "Left offset" "Left offset" "Left offset" "Margin" "Body clearance"];
    for j = 1:6
        xlabel(ax(j),'Time (s)'), ylabel(ax(j),labels(j)+" (m)")
    end
end
