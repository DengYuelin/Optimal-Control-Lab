function fig = plot_noise(r,visible)
    % PLOT_NOISE   Observation time structure and the cost of quieter feedback.
    fig = figure('Color','w','Name','2.6  |  RCA2  •  Observation errors',...
        'Visible',visible,'Position',[40 55 1280 790],'NumberTitle','off');
    layout = tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
    title(layout,'2.6    定位误差同为 2 cm，转向指令会一样吗？','FontSize',18)
    ink = [.12 .18 .25]; blue = [.09 .35 .73]; teal = [0 .50 .40]; orange = [.83 .30 .05];
    colors = [blue;orange;teal];
    a = r.runs(1).white;
    b = r.runs(1).bias;
    ax = nexttile(layout);
    hold(ax,'on')
    stairs(ax,a.time,rad2deg(a.turn),'Color',blue,'LineWidth',1.5)
    stairs(ax,b.time,rad2deg(b.turn),'Color',orange,'LineWidth',2.2)
    xlim(ax,[2.1 4.1])
    xlabel(ax,'时间 (s)'), ylabel(ax,'转向指令 (°)')
    title(ax,'A    随机跳变还是持续偏置？   /   INI，2.4 m/s')
    key(ax,{'随机 ±2 cm','持续 +2 cm'})

    ax = nexttile(layout);
    hold(ax,'on')
    plot(ax,b.s,100*b.eyObs,'--','Color',ink,'LineWidth',1.6)
    plot(ax,b.s,100*b.ey,'Color',orange,'LineWidth',2.2)
    yline(ax,0,':','Color',ink)
    xlim(ax,[28 44])
    xlabel(ax,'中线里程 (m)'), ylabel(ax,'横向偏差 (cm)')
    title(ax,'B    车以为自己在哪里？   /   持续 +2 cm')
    key(ax,{'控制器看到的偏差','真实偏差'})

    ax = nexttile(layout);
    hold(ax,'on')
    q = r.design.search;
    plot(ax,100*q.scaleM,q.directRad,'--','Color',blue,'LineWidth',2)
    plot(ax,100*q.scaleM,q.closedRad,'Color',teal,'LineWidth',2)
    yline(ax,r.design.budget,':','Color',ink,'LineWidth',1.8)
    xlim(ax,[5 15])
    xlabel(ax,'设计中允许的横向偏差尺度 (cm)')
    ylabel(ax,'相邻指令差 RMS (rad)')
    title(ax,'C    设计时是否考虑噪声经车辆返回？   /   直道模型')
    key(ax,{'仅当前观测','含闭环传播','0.064 rad 设计预算'})

    ax = nexttile(layout);
    hold(ax,'on')
    markers = ["o" "s" "^"];
    for i = 1:3
        rows = r.summary(r.summary.mode==r.design.gaussian(i),:);
        plot(ax,rows.commandDiffRad,rows.trueCm,markers(i),'Color',colors(i,:),...
            'MarkerFaceColor',colors(i,:),'MarkerSize',8)
    end
    xline(ax,r.design.budget,':','Color',ink,'LineWidth',1.5)
    xlabel(ax,'相邻指令差 RMS (rad，越左越平稳)')
    ylabel(ax,'真实横向 RMS (cm)')
    title(ax,'D    降低转向抖动的代价   /   INI，三组随机种子')
    key(ax,{'原增益','仅当前观测','含闭环传播'})
    set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei UI')
    set(findall(fig,'Type','axes'),'FontSize',11,'XGrid','on','YGrid','on','GridAlpha',.13)
end

function key(ax,labels)
    legend(ax,labels,'Box','off','Location','southoutside','Orientation','horizontal')
end
