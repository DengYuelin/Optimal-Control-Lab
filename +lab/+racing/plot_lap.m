function fig = plot_lap(r,visible)
    % PLOT_LAP   Read the baseline, grip change and MPCC experiments in order.
    if nargin<2, visible = get(groot,'DefaultFigureVisible'); end
    fig = figure('Color','w','Name',sprintf('2.%d  |  RCA2',r.lesson),...
        'Visible',visible,'Position',[40 50 1280 790],'NumberTitle','off');
    tl = tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
    c = struct('ink',[.09 .17 .26],'orange',[.82 .29 .04],...
        'blue',[.09 .35 .73],'teal',[0 .50 .40],'grey',[.44 .49 .55]);
    switch r.experiment
        case 9
            title(tl,"2."+r.lesson+"    从地图走到一圈可跟踪的参考",'FontSize',18)
            baseline(tl,r,c)
        case 10
            title(tl,"2."+r.lesson+"    路面变滑，是否还需要重算速度？",'FontSize',18)
            replan(tl,r,c)
        case 11
            title(tl,"2."+r.lesson+"    把目标从贴线改为向前推进",'FontSize',18)
            contouring(tl,r,c)
        otherwise
            error('Expected original racing experiment 9, 10 or 11.')
    end
    set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei UI')
    set(findall(fig,'Type','axes'),'FontSize',11,'GridAlpha',.13)
end

function baseline(tl,r,c)
    a = r.pair.runs{1}; b = r.pair.runs{2};
    s = r.pair.route(1:end-1,1);
    ax = panel(tl,'A    仅从占据图生成赛线   /   颜色为目标速度');
    walls(ax)
    scatter(ax,r.line(:,1),r.line(:,2),15,r.normal(:,2),'filled')
    plot(ax,r.line(1,1),r.line(1,2),'o','Color',c.ink,'MarkerFaceColor','w','LineWidth',1.6)
    text(ax,r.line(1,1)+.40,r.line(1,2)+.83,'起点','Color',c.ink,'FontWeight','bold')
    colormap(ax,interp1([0 .5 1],[c.orange;.88 .70 .22;c.teal],linspace(0,1,128)))
    cb = colorbar(ax,'eastoutside');
    cb.Label.String = '目标速度 (m/s)';
    axis(ax,'equal'), axis(ax,'off')
    xlim(ax,[-24 8.5]), ylim(ax,[-4 12])

    ax = panel(tl,'B    把急弯变缓   /   前 24 m');
    plot(ax,s,r.pair.route(1:end-1,5),'Color',c.grey,'LineWidth',1.8)
    plot(ax,s,r.normal(:,3),'Color',c.blue,'LineWidth',2.1)
    xlim(ax,[0 24]), ylabel(ax,'有符号曲率 (1/m)')
    key(ax,{'几何基线','规划赛线'})

    ax = panel(tl,'C    同一份速度表，两辆车能跟上吗？');
    plot(ax,s,r.normal(:,2),'--','Color',c.ink,'LineWidth',1.8)
    plot(ax,a.s,a.v,'Color',c.teal,'LineWidth',2)
    plot(ax,b.s,b.v,'Color',c.orange,'LineWidth',1.8)
    xlim(ax,[0 24]), ylim(ax,[0 3.7]), ylabel(ax,'纵向速度 (m/s)')
    key(ax,{'目标','正常附着','低附着，沿用原计划'})

    ax = panel(tl,'D    全圈误差   /   控制器始终按 μ = 0.75 预测');
    plot(ax,a.s,100*(a.ey-a.yref),'Color',c.teal,'LineWidth',1.6)
    plot(ax,b.s,100*(b.ey-b.yref),'Color',c.orange,'LineWidth',1.6)
    xlim(ax,[0 r.pair.route(end,1)]), ylabel(ax,'相对规划赛线的偏差 (cm)')
    key(ax,{'实际 μ = 0.75','实际 μ = 0.44'})
end

function replan(tl,r,c)
    s = r.pair.route(1:end-1,1);
    a = r.pair.runs;
    colors = [c.blue;c.teal];
    ax = panel(tl,'A    规划器何时开始降低目标速度？');
    speed = [r.normal(:,2) r.low(:,2)];
    for j = 1:2
        plot(ax,s,speed(:,j),'Color',colors(j,:),'LineWidth',2.2)
        k = find(speed(:,j)<3.4-1e-6,1);
        xline(ax,s(k),':','Color',colors(j,:),'HandleVisibility','off','LineWidth',1.2)
        text(ax,s(k)+.10,1.86+.17*(j-1),sprintf('%.2f m',s(k)),'Color',colors(j,:),...
            'FontWeight','bold')
    end
    xlim(ax,[3 14]), ylim(ax,[1.65 3.55]), ylabel(ax,'目标速度 (m/s)')
    key(ax,{'原计划，按 0.75 规划','重规划，按 0.44 规划'})

    ax = panel(tl,'B    第一条低于 −0.20 m/s² 的指令在哪里？');
    yline(ax,-.20,':','Color',c.ink,'HandleVisibility','off')
    for j = 1:2
        % Commands are held in time. Show the actual sampled stations.
        b = a{j};
        plot(ax,b.s,b.brake,'Color',colors(j,:),'LineWidth',1.6)
        k = find(b.s>3 & b.brake<-.20,1);
        plot(ax,b.s(k),b.brake(k),'o','MarkerSize',7,'Color',colors(j,:),...
            'MarkerFaceColor','w','LineWidth',2,'HandleVisibility','off')
        text(ax,b.s(k)-.02,-1.43+.20*(j-1),sprintf('%.2f m',b.s(k)),...
            'Color',colors(j,:),'FontWeight','bold','HorizontalAlignment','center')
    end
    xlim(ax,[3 9]), ylim(ax,[-1.65 3.55]), ylabel(ax,'下发的加速度 (m/s²)')
    key(ax,{'原速度计划','重规划速度'})

    ax = panel(tl,'C    在线 MPC 都知道低附着   /   首段连续弯');
    for j = 1:2
        b = a{j};
        ref = interp1(s,r.normal(:,1),b.sh,'linear','extrap');
        plot(ax,b.sh,100*(b.yh-ref),'.','Color',.65+.35*colors(j,:),...
            'MarkerSize',10,'HandleVisibility','off')
        plot(ax,b.s,100*(b.ey-b.yref),'Color',colors(j,:),'LineWidth',2)
    end
    xlim(ax,[3 14]), ylabel(ax,'相对规划赛线的偏差 (cm)')
    key(ax,{'原计划真值','重规划真值'})
    xlabel(ax,'基线里程 (m)    /    浅色点为控制器收到的估计偏差')

    ax = panel(tl,'D    三次都完赛   /   贴线更准，圈时更短吗？');
    rows = r.summary(2:4,:);
    bars = barh(ax,1:3,rows.rmsCm,.53,'FaceColor','flat','EdgeColor','none');
    bars.CData = [c.orange;colors];
    for j = 1:3
        text(ax,rows.rmsCm(j)+.45,j,sprintf('%.2f cm    %.2f s',rows.rmsCm(j),rows.valid(j)),...
            'Color',c.ink,'VerticalAlignment','middle','FontSize',11)
    end
    set(ax,'YDir','reverse','YTick',1:3,'YTickLabel',{'沿用原状','更新附着','再改速度'},...
        'YGrid','off','YLim',[.45 3.55],'XLim',[0 1.54*max(rows.rmsCm)])
    xlabel(ax,'全圈横向 RMS (cm)    /    末尾数字为有效圈时')
end

function contouring(tl,r,c)
    a = r.pair.runs{1}; b = r.pair.runs{2};
    route = r.pair.route;
    ax = panel(tl,'A    进入第一组弯道   /   已知 μ = 0.44');
    walls(ax)
    keep = route(:,1)<13;
    ref = route(keep,2:3)+route(keep,8).*[-sin(route(keep,4)) cos(route(keep,4))];
    plot(ax,ref(:,1),ref(:,2),'--','Color',c.grey,'LineWidth',1.8)
    rear(ax,a,c.blue)
    rear(ax,b,c.teal)
    axis(ax,'equal')
    xlim(ax,[-23 -14]), ylim(ax,[2.7 9])
    xlabel(ax,'地图 x (m)'), ylabel(ax,'地图 y (m)')
    key(ax,{'规划赛线','贴线组后轴','自主组后轴'})

    ax = panel(tl,'B    同一里程，车速相差多少？');
    plot(ax,a.s,a.v,'Color',c.blue,'LineWidth',2)
    plot(ax,b.s,b.v,'Color',c.teal,'LineWidth',2)
    for s = [6 12]
        xline(ax,s,':','Color',c.ink,'HandleVisibility','off','LineWidth',1.3)
    end
    xlim(ax,[3 15]), ylabel(ax,'实际纵向速度 (m/s)')
    key(ax,{'贴近规划线','自主选线'})

    ax = panel(tl,'C    离开规划线多远？   /   已知 μ = 0.44');
    plot(ax,a.s,100*(a.ey-a.yref),'Color',c.blue,'LineWidth',1.8)
    plot(ax,b.s,100*(b.ey-b.yref),'Color',c.teal,'LineWidth',1.8)
    xlim(ax,[0 route(end,1)]), ylabel(ax,'相对规划赛线的偏差 (cm)')
    key(ax,{'贴近规划线','自主选线'})

    ax = panel(tl,'D    真实附着相同，控制器知道吗？');
    rows = r.summary;
    colors = [c.blue;c.teal;c.blue;c.teal];
    for j = 1:4
        if rows.status(j)=="finished"
            barh(ax,j,rows.valid(j),.51,'FaceColor',colors(j,:),'EdgeColor','none')
            text(ax,rows.valid(j)+.6,j,sprintf('%.2f s',rows.valid(j)),...
                'Color',c.ink,'FontWeight','bold')
        else
            plot(ax,rows.seconds(j),j,'x','LineWidth',2.4,'MarkerSize',9,'Color',c.orange)
            text(ax,rows.seconds(j)+1.2,j,sprintf('%.2f m 处碰墙，无有效圈时',rows.stop(j)),...
                'Color',c.orange,'FontWeight','bold')
        end
    end
    set(ax,'YDir','reverse','YTick',1:4,'YTickLabel',{'已知  ·  贴线','已知  ·  自主',...
        '未知  ·  贴线','未知  ·  自主'},'YGrid','off','YLim',[.4 4.6],'XLim',[0 44])
    xlabel(ax,'仿真时间 (s)    /    未知组仍按 μ = 0.75 预测')
end

function ax = panel(tl,heading)
    ax = nexttile(tl);
    hold(ax,'on'), grid(ax,'on')
    title(ax,heading)
    xlabel(ax,'基线里程 (m)')
end

function key(ax,labels)
    legend(ax,labels,'Box','off','Location','southoutside','Orientation','horizontal')
end

function walls(ax)
    root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    raw = flipud(imread(fullfile(root,'data','RCA2','RCA2.png')));
    wall = double(raw(:,:,1))<=.35*double(max(raw(:)));
    [iy,ix] = find(wall);
    xy = [-24.252060 -8.117816]+.05*([ix iy]-.5);
    plot(ax,xy(:,1),xy(:,2),'.','Color',[.80 .83 .87],...
        'MarkerSize',4,'HandleVisibility','off')
end

function rear(ax,a,color)
    take = a.s<=13;
    plot(ax,a.xCG(take)-.12137*cos(a.yaw(take)),a.yCG(take)-.12137*sin(a.yaw(take)),...
        'Color',color,'LineWidth',2)
end
