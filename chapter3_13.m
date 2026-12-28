function [r,fig] = chapter3_13(visible,folder)
    % CHAPTER3_13   Verify a return and correct the first map using an SE(2) graph.
    % r = chapter3_13(false); disp(r.summary); disp(r.graph.evidence(end,:))
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = ''; end
    [z,scan,truth] = lab.racing.explore_log(folder);
    a = lab.racing.slam_frontend(z,scan);
    g = lab.racing.loop_graph(a,scan);
    r.lesson = 13;
    r.graph = g;
    r.t = g.evidence.t;
    names = "before";
    if g.verified
        names = [names "after"];
        if ~isempty(g.falsePose), names = [names "falsePose" "robust"]; end
    end

    % Reintegrate the same keyframe observations, not an already rasterized
    % map. All hypotheses stop at the same frame and share the same bounds.
    part.angle = scan.angle;
    part.range = scan.range(g.key,:);
    xy = [];
    for k = 1:numel(names)
        xy = [xy;g.(names(k))(g.key,1:2)]; %#ok<AGROW>
    end
    lo = floor(min(xy,[],1))-7;
    hi = ceil(max(xy,[],1))+7;
    bounds = [lo(1) hi(1) lo(2) hi(2)];
    for k = 1:numel(names)
        r.maps.(names(k)) = lab.racing.grid_map(g.(names(k))(g.key,:),part,.05,6,bounds);
    end

    % Independent evaluation: transform the true rear poses to the launch
    % frame once. No trajectory fit, and no use of true end coordinates.
    u = truth{1:4:1+4*(g.frame-1),["xR","yR","psi"]};
    c = cos(u(1,3)); s = sin(u(1,3));
    r.reference = [(u(:,1:2)-u(1,1:2))*[c -s;s c] unwrap(u(:,3))-u(1,3)];
    r.positionM = zeros(g.frame,numel(names));
    r.yawDeg = r.positionM;
    for k = 1:numel(names)
        e = g.(names(k))-r.reference;
        r.positionM(:,k) = hypot(e(:,1),e(:,2));
        r.yawDeg(:,k) = rad2deg(atan2(sin(e(:,3)),cos(e(:,3))));
    end
    r.summary = table(names',100*rms(r.positionM(2:end,:),1)',100*r.positionM(end,:)',...
        rms(r.yawDeg(2:end,:),1)','VariableNames',{'method','positionCm','endCm','yawDeg'});
    if nargout==0
        disp(g.evidence(end,:))
        disp(r.summary)
        if ~g.verified, disp('No verified return. Continue low-speed exploration.'); end
    end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    fig = draw(r,visible);
end

function fig = draw(r,visible)
    [fig,ax,c] = lesson_figure(visible,"3.13   Is this the start or a similar bend?",...
        ["A   Local submaps only" "B   Verified closure" "C   Forced false closure" ...
         "D   Comparing to the first scan" "E   Evidence near the return" "F   Error over the same prefix"]);
    % The equal-aspect map axes can overlap the automatic tiled title on export.
    layout = ax(1).Parent;
    heading = layout.Title.String;
    layout.Title.String = '';
    layout.OuterPosition = [0 0 1 .965];
    annotation(fig,'textbox',[0 .92 1 .075],'String',heading,'FontName','Arial',...
        'FontSize',16,'EdgeColor','none','HorizontalAlignment','center',...
        'VerticalAlignment','middle','Color',c(3,:))
    g = r.graph;
    e = g.evidence;
    names = r.summary.method;
    colors = c([3 2 1 4],:);
    for j = 1:3
        if j>numel(names)
            axis(ax(j),'off')
            text(ax(j),.5,.5,'Insufficient evidence','HorizontalAlignment','center')
            continue
        end
        v = g.(names(j));
        m = r.maps.(names(j));
        imagesc(ax(j),m.x,m.y,double(m.occupied)-.18*double(m.free),[-.18 1])
        colormap(ax(j),[.89 .93 .95;repmat([1 1 1],5,1);.14 .23 .30])
        set(ax(j),'YDir','normal','YGrid','off')
        plot(ax(j),v(:,1),v(:,2),'-','Color',colors(j,:),'LineWidth',1.2)
        plot(ax(j),0,0,'o','MarkerEdgeColor',c(3,:),'MarkerFaceColor','w')
        plot(ax(j),v(end,1),v(end,2),'x','Color',c(1,:),'LineWidth',1.8)
        axis(ax(j),'equal')
        xlim(ax(j),[min(m.x)+4 max(m.x)])
        ylim(ax(j),[min(m.y)+4 max(m.y)-4])
        xlabel(ax(j),'Launch x (m)'), ylabel(ax(j),'Launch y (m)')
    end
    score = e.signatureM;
    score(~isfinite(score)) = NaN;
    plot(ax(4),e.t,score,'Color',c(3,:),'LineWidth',1.1)
    yline(ax(4),.38,'--','Signature limit','Color',c(4,:),'LabelHorizontalAlignment','left')
    if isfinite(g.falseFrame)
        k = g.falseFrame;
        plot(ax(4),e.t(k),score(k),'x','Color',c(1,:),'LineWidth',2,'MarkerSize',9)
    end
    if g.verified
        plot(ax(4),e.t(end),score(end),'o','MarkerFaceColor',c(2,:),'MarkerEdgeColor',c(2,:))
    end
    xlim(ax(4),[0 e.t(end)])
    xlabel(ax(4),'Simulation time (s)'), ylabel(ax(4),'Range difference (m)')
    use = isfinite(e.match(:,1));
    plot(ax(5),e.t,e.match(:,1),'.-','Color',c(2,:),'LineWidth',1.6,'MarkerSize',10)
    yline(ax(5),0,':','Launch plane','LabelHorizontalAlignment','left')
    if any(use)
        xlim(ax(5),[max(0,e.t(find(use,1))-.1) e.t(end)+.05])
        ylim(ax(5),[min(e.match(use,1))-.15 max(.30,max(e.match(use,1))+.10)])
    else
        text(ax(5),.5,.6,'No consistent scan alignment','Units','normalized','HorizontalAlignment','center')
    end
    xlabel(ax(5),'Simulation time (s)'), ylabel(ax(5),'Matched forward offset (m)')
    b = bar(ax(6),r.summary.positionCm,'FaceColor','flat','CData',colors(1:numel(names),:));
    labels = ["Local" "Verified" "False" "Cauchy"];
    set(ax(6),'XTick',1:numel(names),'XTickLabel',labels(1:numel(names)))
    if all(b.YData>0)
        base = min(b.YData)/2;
        b.BaseValue = base;
        set(ax(6),'YScale','log')
        ylim(ax(6),[base 2*max(b.YData)])
    end
    for j = 1:numel(names)
        text(ax(6),j,1.12*b.YData(j),sprintf('%.1f',b.YData(j)),...
            'HorizontalAlignment','center','VerticalAlignment','bottom')
    end
    ylabel(ax(6),'Rear position RMSE (cm)')
end
