function fig = plot_dynamics(r,visible)
    % PLOT_DYNAMICS   Axle model, independent manoeuvre and track predictions.
    fig = figure('Color','w','Name','2.4  |  RCA2  •  Lateral dynamics',...
        'Visible',visible,'Position',[40 55 1280 790],'NumberTitle','off');
    tl = tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
    title(tl,'2.4    前轮已经回正，车头还在转吗？','FontSize',18)
    ink = [.09 .17 .26]; orange = [.82 .30 .05];
    blue = [.09 .35 .73]; teal = [0 .52 .41];
    colors = [ink;orange;blue;teal];

    ax = nexttile(tl);
    hold(ax,'on')
    cap = r.q.limit(1);
    angle = -14:.1:14;
    force = r.q.C(1)*deg2rad(angle);
    plot(ax,angle,force,'LineWidth',2,'Color',blue)
    plot(ax,angle,cap*tanh(force/cap),'LineWidth',2.5,'Color',teal)
    yline(ax,[-cap cap],':','Color',ink,'LineWidth',1.4)
    xlabel(ax,'前轴侧偏角 (°)'), ylabel(ax,'前轴侧向力 (N)')
    xlim(ax,[-14 14])
    title(ax,'A    小角度斜率相同，大角度时力有多大？')
    key(ax,{'线性','平滑限幅','静载附着上限'})

    ax = nexttile(tl);
    b = r.tests(4);
    drawRates(ax,b.data.time,b.data.yawRate,b,colors)
    title(ax,'B    独立打轮实验   /   2.4 m/s，指令 ±0.32 rad')
    xlim(ax,[0 1.4])
    ax = nexttile(tl);
    a = r.traces(3);
    drawRates(ax,a.t,a.observed,a,colors)
    title(ax,'C    RCA2 首段   /   2.4 m/s，控制周期 40 ms')
    xlim(ax,[.5 a.t(end)])

    ax = nexttile(tl);
    y = r.yaw;
    hold(ax,'on')
    for i = 1:3
        plot(ax,(1:4)+(i-2)*.13,y{:,3+i},'o','Color',colors(i+1,:),...
            'MarkerFaceColor',colors(i+1,:),'MarkerSize',8)
    end
    set(ax,'YScale','log','YLim',[1e-5 1],'XLim',[.55 4.45],'XTick',1:4,...
        'XTickLabel',compose('%.1f / %d',y.target,y.periodMs),'YMinorGrid','off')
    ylabel(ax,'横摆角速度 RMSE (rad/s，对数轴)')
    xlabel(ax,'目标车速 (m/s)  /  控制周期 (ms)')
    title(ax,'D    哪个模型更准？   /   同一段中线 24–27.9 m')
    key(ax,{'运动学','线性','平滑限幅'})
    set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei UI')
    set(findall(fig,'Type','axes'),'FontSize',11,'XGrid','on','YGrid','on','GridAlpha',.13)
end

function drawRates(ax,t,truth,a,colors)
    hold(ax,'on')
    plot(ax,t,truth,'Color',colors(1,:),'LineWidth',3)
    plot(ax,t,a.kinematic.yawRate,':','Color',colors(2,:),'LineWidth',2.1)
    plot(ax,t,a.linear.yawRate,'--','Color',colors(3,:),'LineWidth',2)
    plot(ax,t,a.bounded.yawRate,'-.','Color',colors(4,:),'LineWidth',1.8)
    xlabel(ax,'时间 (s)'), ylabel(ax,'横摆角速度 (rad/s)')
    key(ax,{'INI','运动学','线性','平滑限幅'})
end

function key(ax,labels)
    legend(ax,labels,'Box','off','Location','southoutside','Orientation','horizontal')
end
