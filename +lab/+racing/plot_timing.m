function fig = plot_timing(r,visible)
    % PLOT_TIMING   Read the evidence in order: wheel, model, track, timing sweep.
    fig = figure('Color','w','Name','2.3  |  RCA2  •  Timing','Visible',visible,...
        'Position',[40 45 1310 830],'NumberTitle','off');
    tl = tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
    title(tl,'2.3    同一套 PID，为什么换车后会碰墙？','FontSize',18)
    blue = [.10 .32 .64]; teal = [0 .47 .40]; red = [.79 .25 .08];
    grey = [.47 .52 .59]; ink = [.08 .18 .29];

    ax = nexttile(tl);
    hold(ax,'on')
    a = r.pairs(2).runs(2);
    stairs(ax,a.t,rad2deg(a.applied([1:end end],1)),'Color',red,'LineWidth',1.6)
    plot(ax,a.t,rad2deg(a.actual),'Color',teal,'LineWidth',2.6)
    plot(ax,a.t(1:3:end),rad2deg(a.reconstructed(1:3:end)),'o',...
        'Color',blue,'MarkerSize',5,'LineWidth',1.1)
    viewRow = r.pairs(2).summary(2,:);
    xline(ax,viewRow.rateTime,':','限速','LabelVerticalAlignment','top','Color',ink)
    xline(ax,viewRow.angleTime,':','指令打满','LabelVerticalAlignment','top','Color',ink)
    xlim(ax,[.48 .96]), ylim(ax,[-30 31]), grid(ax,'on')
    ylabel(ax,'前轮角 (°)'), xlabel(ax,'INI 时间 (s)')
    title(ax,'A    同一串指令能复现轮角吗？   /   2.4 m/s')
    legend(ax,'到达的指令','INI 轮角','MATLAB 重放','Box','off',...
        'Location','southoutside','Orientation','horizontal')

    ax = nexttile(tl);
    hold(ax,'on')
    series = [r.models.rate(1) r.models.lag(1) r.models.servo(1)];
    colororder(ax,[blue;teal;red])
    for b = series
        plot(ax,b.t,100*cummax(abs(b.ey)),'LineWidth',2)
    end
    set(ax,'YScale','log','YLim',[.01 110],'YTick',[.01 .1 1 10 100])
    grid(ax,'on'), xlim(ax,[1 19])
    ylabel(ax,'累计最大绝对偏差 (cm)'), xlabel(ax,'MATLAB 时间 (s)')
    title(ax,'B    分开施加与叠加后的差别   /   1.2 m/s')
    legend(ax,'仅限速','仅比例伺服','比例伺服 + 限速',...
        'Location','southoutside','Orientation','horizontal','Box','off')

    ax = nexttile(tl);
    hold(ax,'on')
    plot(ax,r.p.xy(:,1),r.p.xy(:,2),'--','Color',grey,'LineWidth',1.5)
    for j = 1:2
        a = r.pairs(1).runs(j);
        colors = [teal;red];
        plot(ax,a.X(:,1),a.X(:,2),'Color',colors(j,:),'LineWidth',1.8)
        if a.status=="contact"
            plot(ax,a.X(end,1),a.X(end,2),'x','MarkerSize',12,...
                'Color',colors(j,:),'LineWidth',2.2,'HandleVisibility','off')
        end
    end
    axis(ax,'equal'), axis(ax,'padded'), grid(ax,'on')
    xlabel(ax,'x (m)'), ylabel(ax,'y (m)')
    title(ax,'C    只改变采样周期   /   INI   1.2 m/s')
    legend(ax,'给定中线','20 ms','40 ms','Location','northwest','Box','off')

    ax = nexttile(tl);
    axis(ax,[0 1 0 1]), axis(ax,'off')
    title(ax,'D    C++ 控制 INI    /    终止时的中线位置')
    names = ["20 ms","40 ms 基准","80 ms","40 ms + 80 ms 延迟","40 ms + 丢一拍"];
    ids = ["servo20","servo","servo80","servoQ","servoMiss"];
    text(ax,.01,.91,'控制周期与条件','Color',ink,'FontWeight','bold')
    for j = 1:2
        x = .54+(j-1)*.30;
        text(ax,x,.91,sprintf('%.1f m/s',r.p.speeds(j)),'Color',ink,...
            'HorizontalAlignment','center','FontWeight','bold')
    end
    for i = 1:numel(names)
        y = .91-.146*i;
        text(ax,.01,y,names(i),'Color',ink)
        for j = 1:2
            b = r.ini(r.ini.id==ids(i) & r.ini.target==r.p.speeds(j),:);
            x = .54+(j-1)*.30;
            state = "碰墙"; c = red;
            if b.status=="finished", state = "通过"; c = teal; end
            if b.status=="timeout", state = "超时"; c = grey; end
            s = sprintf('%s  %.2f m',state,b.stopM);
            if ids(i)=="servoMiss" && ~b.missed, s = '未到触发点'; c = grey; end
            rectangle(ax,'Position',[x-.14 y-.062 .28 .124],...
                'FaceColor',.89*[1 1 1]+.11*c,'EdgeColor','none')
            text(ax,x,y,s,'Color',c,'HorizontalAlignment','center','FontWeight','bold')
        end
    end
    text(ax,.01,.035,'起点 24 m     /     终点 44 m     /     单次丢指令在 28.5 m 后触发','Color',grey)
    set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei UI')
    set(findall(fig,'Type','axes'),'FontSize',11,'GridAlpha',.12)
end
