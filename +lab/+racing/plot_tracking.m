function fig = plot_tracking(r,visible)
    % PLOT_TRACKING   Separate changes in feedback, feedforward and gain design.
    fig = figure('Color','w','Name','2.5  |  RCA2  •  LQR & TVLQR',...
        'Visible',visible,'Position',[40 50 1280 790],'NumberTitle','off');
    tl = tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
    title(tl,'2.5    同一段 S 弯，改善来自哪里？','FontSize',18)
    ink = [.09 .17 .26]; orange = [.83 .30 .05];
    blue = [.09 .35 .73]; teal = [0 .50 .40];
    b = r.runs(2).ini;

    ax = nexttile(tl);
    hold(ax,'on')
    plot(ax,b.pid.t,rad2deg(b.pid.actual),'Color',orange,'LineWidth',2.2)
    plot(ax,b.fixed.t,rad2deg(b.fixed.actual),'Color',blue,'LineWidth',2.2)
    xlim(ax,[0 2.4])
    xlabel(ax,'起步后时间 (s)'), ylabel(ax,'实际前轮角 (°)')
    title(ax,'A    换反馈，保留原舵机   /   INI，2.4 m/s')
    key(ax,{'PID','固定 LQR，无前馈'})

    ax = nexttile(tl);
    hold(ax,'on')
    plot(ax,b.fixed.s,100*b.fixed.ey,'Color',blue,'LineWidth',2)
    plot(ax,b.feed.s,100*b.feed.ey,'Color',teal,'LineWidth',2)
    xlim(ax,[28 44]), yline(ax,0,':','Color',ink)
    xlabel(ax,'中线里程 (m)'), ylabel(ax,'横向偏差 (cm)')
    title(ax,'B    固定增益，只加弯道前馈   /   INI，2.4 m/s')
    key(ax,{'无前馈','有前馈'})

    ax = nexttile(tl);
    hold(ax,'on')
    d = r.design(2);
    plot(ax,d.tv(:,1),d.tv(:,4),'Color',teal,'LineWidth',2)
    yline(ax,d.K(1),'--','Color',blue,'LineWidth',1.8)
    yline(ax,d.K0(1),':','Color',orange,'LineWidth',2)
    xlim(ax,[28 44]), ylim(ax,[3 4.15])
    xlabel(ax,'中线里程 (m)'), ylabel(ax,'横向偏差增益 K_y (rad/m)')
    title(ax,'C    直道增益和沿程增益相差多少？')
    key(ax,{'TVLQR  2.4 m/s','直道  2.4 m/s','直道  1.2 m/s'})

    ax = nexttile(tl);
    hold(ax,'on')
    rows = r.ini(r.ini.mode~="pid",:);
    y = reshape(rows.rmsCm,4,2);
    bars = bar(ax,y,.84,'EdgeColor','none');
    bars(1).FaceColor = blue;
    bars(2).FaceColor = teal;
    for j = 1:2
        text(ax,bars(j).XEndPoints,bars(j).YEndPoints+.10,compose('%.2f',y(:,j)),...
            'HorizontalAlignment','center','VerticalAlignment','bottom','Color',ink,'FontSize',10)
    end
    ylim(ax,[0 max(1,max(y,[],'all','omitnan')*1.18)])
    set(ax,'XTick',1:4,'XTickLabel',{'固定','固定 + 前馈','分速度 + 前馈','TVLQR'})
    ylabel(ax,'横向 RMS (cm)')
    title(ax,'D    只给通过全段的车评分   /   INI，28–44 m')
    key(ax,{'1.2 m/s','2.4 m/s'})
    set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei UI')
    set(findall(fig,'Type','axes'),'FontSize',11,'XGrid','on','YGrid','on','GridAlpha',.13)
    ax.XGrid = 'off';
end

function key(ax,labels)
    legend(ax,labels,'Box','off','Location','southoutside','Orientation','horizontal')
end
