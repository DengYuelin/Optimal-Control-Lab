function fig = plot_clocks(r,visible)
    % PLOT_CLOCKS   Follow one packet, one decision and one held command on INI.
    if nargin<2, visible = get(groot,'DefaultFigureVisible'); end
    pick = r.exchange.exchangeMs==30 & r.exchange.target==1.2;
    a = r.packets{pick};
    fig = figure('Name','2.3  |  INI clocks','Visible',visible,'Color','w',...
        'NumberTitle','off','Position',[65 60 1170 715]);
    layout = tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
    ink = [.09 .17 .26]; blue = [.09 .35 .73]; teal = [0 .50 .40]; orange = [.82 .30 .05];
    title(layout,'2.3    收发每 30 ms，控制每 40 ms，什么时候读到旧状态？','FontSize',17)
    ax = nexttile(layout,[1 2]);
    hold(ax,'on')
    t = 1000*a.t(1:25);
    active = a.tick(1:25)>0;
    exchange = a.observationAge(1:25)==0;
    plot(ax,t,ones(size(t)),'o','Color',ink,'MarkerSize',5)
    plot(ax,t(exchange),2*ones(nnz(exchange),1),'s','MarkerSize',8,'MarkerFaceColor',blue,'Color',blue)
    plot(ax,t(active),3*ones(nnz(active),1),'o','MarkerSize',9,'MarkerFaceColor',orange,'Color',orange)
    for k = find(active)'
        stamp = t(k)-1000*a.observationAge(k);
        send = t(find(exchange & t>=t(k),1));
        plot(ax,[stamp t(k)],[2 3],'-','Color',blue,'LineWidth',1.4)
        plot(ax,[t(k) send],[3 2],'--','Color',orange,'LineWidth',1.4)
        text(ax,t(k),3.30,sprintf('间隔 %d ms',round(t(k)-stamp)),...
            'HorizontalAlignment','center','Color',ink,'FontSize',10)
    end
    set(ax,'YTick',1:3,'YTickLabel',{'物理推进','接口收发','PID 更新'},...
        'YLim',[.6 3.75],'XTick',0:10:240,'XLim',[-10 250],'XGrid','on')
    xlabel(ax,'仿真时间 (ms)')
    title(ax,'A    蓝线追溯观测来源，橙色虚线指向下发时刻')
    ax = nexttile(layout);
    stairs(ax,t,1000*a.commandAge(1:25),'LineWidth',1.9,'Color',orange)
    hold(ax,'on')
    plot(ax,t(active),1000*a.observationAge(active),...
        'o','MarkerFaceColor',blue,'Color',blue,'MarkerSize',6)
    xlabel(ax,'仿真时间 (ms)'), ylabel(ax,'经过时间 (ms)')
    title(ax,'B    车上使用的命令已保持多久？')
    set(ax,'XLim',[-5 245],'XTick',0:40:240,'YLim',[-4 62],'YGrid','on')
    legend(ax,{'车上命令年龄','PID 读取时的观测年龄'},'Location','north','Orientation','horizontal','Box','off')
    ax = nexttile(layout);
    [~,peak] = max(abs(a.requested-a.sent));
    range = abs(a.t-a.t(peak))<=.25;
    stairs(ax,a.t(range),rad2deg(a.requested(range)),'LineWidth',1.7,'Color',orange)
    hold(ax,'on')
    stairs(ax,a.t(range),rad2deg(a.sent(range)),'--','LineWidth',1.7,'Color',blue)
    plot(ax,a.t(range),rad2deg(a.wheel(range)),'LineWidth',2,'Color',teal)
    xlabel(ax,'仿真时间 (s)'), ylabel(ax,'前轮转角 (°)')
    title(ax,'C    请求与下发相差最大的一段')
    legend(ax,{'PID 请求','下发','实际轮角'},'Orientation','horizontal','Location','north','Box','off')
    xlim(ax,[min(a.t(range)),max(a.t(range))])
    ylim(ax,[-31 38])
    set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei UI')
end
