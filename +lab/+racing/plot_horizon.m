function fig = plot_horizon(r,visible)
    % PLOT_HORIZON   Compare planning, replanning and delivery in lessons 2.7, 2.8 and 2.11.
    if nargin<2, visible = get(groot,'DefaultFigureVisible'); end
    fig = figure('Color','w','Visible',visible,'NumberTitle','off',...
        'Name',sprintf('2.%d  |  RCA2',r.lesson),'Position',[40 50 1280 790]);
    layout = tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
    palette = [.09 .35 .73;0 .50 .40;.83 .30 .05;.12 .18 .25];
    switch r.experiment
        case 6
            title(layout,"2."+r.lesson+"    车速还低于目标，为什么已经刹车？",'FontSize',18)
            feedback(layout,r,palette)
        case 7
            title(layout,"2."+r.lesson+"    每 40 ms 重算一次，换来了什么？",'FontSize',18)
            rolling(layout,r,palette)
        case 8
            title(layout,"2."+r.lesson+"    这一拍算出的动作，车收到了吗？",'FontSize',18)
            deadline(layout,r,palette)
        otherwise
            error('lab:Lesson','Expected original racing experiment 6, 7 or 8.')
    end
    set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei UI')
    set(findall(fig,'Type','axes'),'FontSize',11,'GridAlpha',.13)
end

function feedback(t,r,c)
    a = r.pair.runs{1};
    b = r.pair.runs{2};
    event = 2.20;
    [~,k] = min(abs(a.t-event));
    window = [1.65 3.05];
    ax = tile(t,'A    实际车速与沿途目标   /   iLQR，种子 2601',...
        '时间 (s)','纵向速度 (m/s)');
    plot(ax,a.t,a.vref,'--','Color',c(4,:),'LineWidth',2)
    plot(ax,a.t,a.v,'Color',c(1,:),'LineWidth',2.3)
    stamp(ax,event,c(3,:))
    plot(ax,event,a.vh(k),'d','Color',c(3,:),'MarkerFaceColor',c(3,:))
    plot(ax,event,a.v(k),'o','Color',c(1,:),'MarkerFaceColor',c(1,:))
    xlim(ax,window), ylim(ax,[2.05 3.25])
    key(ax,{'当前位置的目标','车辆实际速度','2.20 s 的估计速度'})

    ax = tile(t,'B    2.20 s 时已下发负加速度   /   种子 2601',...
        '时间 (s)','加速度指令 (m/s²)');
    stairs(ax,a.t,a.brake,'Color',c(1,:),'LineWidth',2.3)
    stairs(ax,b.t,b.brake,'--','Color',c(2,:),'LineWidth',1.8)
    stamp(ax,event,c(3,:))
    yline(ax,0,':','Color',c(4,:))
    plot(ax,event,a.brake(k),'o','Color',c(3,:),'MarkerFaceColor',c(3,:))
    xlim(ax,window)
    key(ax,{'iLQR','iLQG'})

    ax = tile(t,'C    指令越大，执行端的扰动越大   /   限幅前',...
        '时间 (s)','转角扰动标准差 (rad)');
    % The logged sent angle precedes multiplication and the final saturation.
    stairs(ax,a.t(1:end-1),.32*abs(a.sent(1:end-1)),'Color',c(1,:),'LineWidth',1.8)
    stairs(ax,b.t(1:end-1),.32*abs(b.sent(1:end-1)),'--','Color',c(2,:),'LineWidth',1.8)
    xlim(ax,[2 4]), ylim(ax,[0 .16])
    key(ax,{'iLQR','iLQG'})

    ax = tile(t,'D    单独开关执行扰动   /   配对种子 2601',...
        '离线轨迹反馈','横向 RMS (cm)');
    methods = ["ilqr" "ilqg"];
    err = zeros(2,2);
    for j = 1:2
        err(j,1) = r.quiet.rmsCm(r.quiet.mode==methods(j) & r.quiet.seed==2601);
        err(j,2) = r.summary.rmsCm(r.summary.mode==methods(j) & r.summary.seed==2601);
    end
    grouped(ax,err,{'iLQR','iLQG'},c([4 3],:),'%.2f')
    key(ax,{'仅观测噪声','再加 32% 执行扰动'})
end

function rolling(t,r,c)
    ax = tile(t,'A    相同初态与零初值   /   MATLAB 预测 15 拍',...
        '未来时间 (s)','预测横向偏差 (cm)');
    s = .04*(0:size(r.local.x,1)-1);
    plot(ax,s,100*r.linear.x(:,2),'o-','Color',c(1,:),'LineWidth',1.8,'MarkerSize',4)
    plot(ax,s,100*r.local.x(:,2),'s-','Color',c(2,:),'LineWidth',1.8,'MarkerSize',4)
    xlim(ax,[0 s(end)]), ylim(ax,'padded')
    key(ax,{'线性推进 1 轮','非线性推进，最多 2 轮'})

    ax = tile(t,'B    每拍重算后的实际跟踪   /   INI，种子 2601',...
        '中线里程 (m)','相对参考线的偏差 (cm)');
    for j = 1:2
        a = r.pair.runs{j};
        plot(ax,a.s,100*(a.ey-a.yref),'Color',c(j,:),'LineWidth',1.9)
    end
    xlim(ax,[28 44]), yline(ax,0,':','Color',c(4,:))
    key(ax,{'线性化 MPC','NMPC'})

    ax = tile(t,'C    一次请求需要多久？   /   三次运行的平均值',...
        '决策方法','在线请求均值 (μs)');
    methods = ["ilqr" "ilqg" "linear" "nmpc"];
    labels = {'iLQR','iLQG','线性化 MPC','NMPC'};
    colors = c([4 3 1 2],:);
    elapsed = zeros(4,1);
    for j = 1:4
        elapsed(j) = mean(r.summary.meanUs(r.summary.mode==methods(j)));
    end
    bars = bar(ax,elapsed,.56,'FaceColor','flat','EdgeColor','none');
    bars.CData = colors;
    values(ax,1:4,elapsed,'%.2f')
    ylim(ax,[0 1.17*max(elapsed)])
    set(ax,'XTick',1:4,'XTickLabel',labels,'XGrid','off')

    ax = tile(t,'D    更贴线还是更接近目标速度？   /   每点一次运行',...
        '速度 RMS (m/s)','横向 RMS (cm)');
    shapes = {'o','s','^','d'};
    for j = 1:4
        m = r.summary(r.summary.mode==methods(j),:);
        plot(ax,m.speedRms,m.rmsCm,'LineStyle','none','Marker',shapes{j},...
            'MarkerSize',8,'MarkerFaceColor',colors(j,:),'Color',colors(j,:))
    end
    axis(ax,'padded')
    key(ax,labels)
end

function deadline(t,r,c)
    a = r.pair.runs{1};
    b = r.pair.runs{2};
    f = r.failure;
    event = b.t(83);
    ax = tile(t,'A    热启动缩短了请求时间吗？   /   每组 195 拍',...
        '耗时统计','在线请求耗时 (μs)');
    cols = {'meanUs','p95Us','maxUs'};
    times = [r.summary{r.summary.mode=="cold",cols};r.summary{r.summary.mode=="warm",cols}];
    grouped(ax,times',{'均值','P95','最大值'},c([4 1],:),'%.1f')
    key(ax,{'冷启动','热启动'})

    ax = tile(t,'B    候选已算出，迟到后仍保持旧值   /   tick 82',...
        '时间 (s)','转向目标 (rad)');
    stairs(ax,b.t,b.steer,'Color',c(1,:),'LineWidth',2.8)
    stairs(ax,b.t,b.sent,'--','Color',c(3,:),'LineWidth',2.1)
    plot(ax,event,b.sent(83),'o','Color',c(3,:),'MarkerFaceColor',c(3,:))
    plot(ax,event,b.steer(83),'o','Color',c(1,:),'MarkerFaceColor',c(1,:))
    zoomEvent(ax,event,c(4,:))
    key(ax,{'求解器提出','调度器下发'})

    ax = tile(t,'C    迟到保持旧动作，输入失败时减速',...
        '时间 (s)','下发加速度 (m/s²)');
    stairs(ax,a.t,a.brake,'Color',c(1,:),'LineWidth',2.4)
    stairs(ax,b.t,b.brake,'--','Color',c(3,:),'LineWidth',2.1)
    stairs(ax,f.t,f.brake,':','Color',c(2,:),'LineWidth',2.6)
    plot(ax,event,f.brake(83),'o','Color',c(2,:),'MarkerFaceColor',c(2,:))
    zoomEvent(ax,event,c(4,:))
    ylim(ax,'padded')
    key(ax,{'正常热启动','强制迟到','无效观测'})

    ax = tile(t,'D    少交付一拍后，实际车速怎样变化？',...
        '时间 (s)','相对正常组的速度差 (m/s)');
    plot(ax,b.t,b.v-interp1(a.t,a.v,b.t),'Color',c(3,:),'LineWidth',2)
    plot(ax,f.t,f.v-interp1(a.t,a.v,f.t),'Color',c(2,:),'LineWidth',2)
    stamp(ax,event,c(4,:))
    yline(ax,0,':','Color',c(4,:))
    xlim(ax,[event-.12 event+.72])
    key(ax,{'强制迟到','无效观测'})
end

function ax = tile(layout,heading,x,y)
    ax = nexttile(layout);
    hold(ax,'on'), grid(ax,'on')
    xlabel(ax,x), ylabel(ax,y), title(ax,heading)
end

function key(ax,labels)
    legend(ax,labels,'Box','off','Location','southoutside','Orientation','horizontal')
end

function grouped(ax,y,labels,colors,fmt)
    bars = bar(ax,y,.84,'EdgeColor','none');
    for j = 1:2
        bars(j).FaceColor = colors(j,:);
        values(ax,bars(j).XEndPoints,bars(j).YEndPoints,fmt)
    end
    ylim(ax,[0 1.17*max(y,[],'all')])
    set(ax,'XTick',1:size(y,1),'XTickLabel',labels,'XGrid','off')
end

function values(ax,x,y,fmt)
    text(ax,x,y,compose(fmt,y),'HorizontalAlignment','center',...
        'VerticalAlignment','bottom','Color',[.09 .17 .26],'FontSize',10)
end

function stamp(ax,t,c)
    xline(ax,t,':','Color',c,'LineWidth',1.4,'HandleVisibility','off')
end

function zoomEvent(ax,t,c)
    stamp(ax,t,c)
    set(ax,'XLim',t+[-.12 .16],'XTick',t+(-3:4)*.04)
end
