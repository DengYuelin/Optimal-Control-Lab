function fig = plot_benchmark(r,visible)
    % PLOT_BENCHMARK   Each dashboard compares independent, fully scored INI runs.
    if nargin<2, visible = get(groot,'DefaultFigureVisible'); end
    % Pre-migration MAT files stored the original ID only in r.lesson.
    if ~isfield(r,'experiment')
        r.experiment = r.lesson;
        r.lesson = lab.racing.experiment_lesson(r.experiment);
    end
    n = r.experiment;
    if n<=8, fig = lab.racing.plot_horizon(r,visible); return; end
    if n<=11, fig = lab.racing.plot_lap(r,visible); return; end
    a = r.pair.runs{1};
    b = r.pair.runs{2};
    t = r.summary;
    color = [.14 .32 .63; 0 .50 .42; .82 .31 .06; .52 .28 .68];
    labels = r.pair.labels;
    headings = ["同一份 GP，什么时候重算动作？","学会预测，还是记住出弯后的代价？",...
        "模型修正和历史终端条件能互补吗？","从策略训练到完整地图","陌生路面上的首次表现与追加练习"];
    fig = figure('Visible',visible,'Color','w','Position',[40 60 1270 775],...
        'Name',sprintf('2.%d  |  RCA2',r.lesson),'NumberTitle','off');
    tl = tiledlayout(fig,2,2,'Padding','compact','TileSpacing','compact');
    title(tl,sprintf('2.%d    %s',r.lesson,headings(n-11)),'FontSize',18)
    for i = 1:4
        ax(i) = nexttile(tl); %#ok<AGROW>
        hold(ax(i),'on')
        grid(ax(i),'on')
        colororder(ax(i),color)
    end
    switch n
        case 12
            % Normalize each output separately because the two units differ.
            loss = r.quality{:,:};
            bar(ax(1),1:2,100*loss(2,:)./loss(1,:),.48,'FaceColor',color(2,:))
            yline(ax(1),100,'--','未修正','LabelVerticalAlignment','bottom')
            ylim(ax(1),[0 120]), xlim(ax(1),[.3 2.7])
            set(ax(1),'XTick',1:2,'XTickLabel',{'航向误差变化率','纵向加速度'})
            caption(ax(1),'A    独立验证圈的单步预测','相对 RMSE (%)')
            byDistance(ax(2),a,b,'ey',100,labels,[24 44],'中线里程 (m)')
            caption(ax(2),'B    同一份 GP，种子 1211','横向偏差 (cm)')
            methods = ["ilqg" "gpilqg" "mpc" "gpmpc" "margin"];
            names = {'iLQG','GP-iLQG','MPC','GP-MPC','增加余量'};
            for j = 1:numel(methods)
                m = t.mode==methods(j);
                scatter(ax(3),j+[-.045 .045],t.rmsCm(m),55,color(1:2,:),'filled')
                scatter(ax(4),j+[-.045 .045],t.p95Us(m),55,color(1:2,:),'filled')
            end
            set(ax(3:4),'XLim',[.55 5.45],'XTick',1:5,'XTickLabel',names)
            ylim(ax(3),[min(t.rmsCm)-.14 max(t.rmsCm)+.15])
            set(ax(4),'YScale','log','YLim',[.65*min(t.p95Us) 1.5*max(t.p95Us)])
            caption(ax(3),'C    两个配对种子   /   蓝 1211，绿 1212','横向 RMS (cm)')
            caption(ax(4),'D    只计在线请求，准备时间另计','耗时 P95 (μs，对数轴)')
        case 13
            m = r.memory;
            plot(ax(1),m(:,1),m(:,6),'LineWidth',2)
            xline(ax(1),25.1,':'), xline(ax(1),39.5,':')
            xlabel(ax(1),'基线里程 (m)')
            caption(ax(1),'A    成功圈提供的终端代价','距终点剩余时间 (s)')
            byDistance(ax(2),a,b,'v',1,labels,[25.1 39.5])
            plot(ax(2),m(:,1),m(:,4),'--','Color',[.48 .48 .48],...
                'HandleVisibility','off','LineWidth',1.1)
            xline(ax(2),31,':','换向','HandleVisibility','off')
            caption(ax(2),'B    首轮实速，灰色为历史速度','纵向车速 (m/s)')
            byDistance(ax(3),a,b,'ey',100,labels,[25.1 39.5])
            caption(ax(3),'C    自主选线，允许偏离中线','相对基线的后轴偏移 (cm)')
            select = t.round==0 & ismember(t.mode,["gp","lmpc"]);
            bar(ax(4),[t.entryS(select) t.exitS(select)],'stacked','EdgeColor','none')
            set(ax(4),'XTick',1:2,'XTickLabel',labels,'XLim',[.4 2.6])
            caption(ax(4),'D    同一段 S 弯，分开计时','首轮分段用时 (s)')
            key(ax(4),["25.1–31 m" "31–39.5 m"])
        case 14
            methods = ["base" "gp" "lmpc" "fusion"];
            names = ["基准" "GP-MPC" "LMPC" "融合"];
            for m = methods
                q = t(t.mode==m,:);
                plot(ax(1),q.round+1,q.valid,'-o','LineWidth',2)
                plot(ax(2),q.round+1,q.bendS,'-o','LineWidth',2)
                plot(ax(3),q.round+1,q.p95Us,'-o','LineWidth',2)
            end
            set(ax(1:3),'XLim',[.84 3.16],'XTick',1:3)
            for j = 1:3
                key(ax(j),names), xlabel(ax(j),'独立起步的实验轮次')
            end
            caption(ax(1),'A    哪一组整圈最快？','有效圈时 (s)')
            caption(ax(2),'B    哪一组在 S 弯改善最多？','25.1–39.5 m 用时 (s)')
            caption(ax(3),'C    融合的在线计算开销','耗时 P95 (μs)')
            byDistance(ax(4),a,b,'v',1,labels,[25.1 39.5])
            caption(ax(4),'D    第三轮的实际车速','纵向车速 (m/s)')
        case 15
            h = r.training;
            x = h.steps/1e6;
            plot(ax(1),x,h.val_finish*100,'Color',[.67 .74 .81])
            plot(ax(1),x,movmean(h.val_finish*100,[9 0]),'LineWidth',2,'Color',color(1,:))
            j = find(h.selected,1,'last');
            plot(ax(1),x(j),100*h.val_finish(j),'o','MarkerFaceColor',color(3,:),...
                'MarkerEdgeColor','none','MarkerSize',8)
            xlabel(ax(1),'累计训练交互 (百万步)'), ylim(ax(1),[-5 108])
            caption(ax(1),'A    训练环境验证   /   橙点为部署权重','验证完赛率 (%)')
            plot(ax(2),x,h.val_speed,'LineWidth',1.6)
            xlabel(ax(2),'累计训练交互 (百万步)')
            caption(ax(2),'B    训练环境中的验证车速','平均速度 (m/s)')
            byDistance(ax(3),a,b,'v',1,labels,[0 98])
            caption(ax(3),'C    完整 INI 地图，同一策略','纵向车速 (m/s)')
            byDistance(ax(4),a,b,'ey',100,labels,[55 78])
            caption(ax(4),'D    局部放大   /   不给策略真实附着','相对基线的后轴偏移 (cm)')
        case 16
            methods = ["ilqg" "gpilqg" "mpc" "gpmpc" "mpcc" "gprace" "lmpc" "fusion" "sac"];
            names = ["iLQG" "GP-iLQG" "MPC" "GP-MPC" "MPCC" "GP 竞速" "LMPC" "融合" "SAC"];
            for j = 1:2
                mu = [.53 .48];
                scorecard(ax(j),t(t.mu==mu(j),:),methods,names,color)
                title(ax(j),sprintf('%s    μ = %.2f    /    有效圈时 (s)',char(64+j),mu(j)))
            end
            first = plot(ax(3),a.t,a.s,'--','LineWidth',2.5);
            post = plot(ax(3),b.t,b.s,'LineWidth',2);
            uistack(first,'top')
            plot(ax(3),a.t(end),a.s(end),'x','Color',color(3,:),'LineWidth',2,...
                'MarkerSize',11,'HandleVisibility','off')
            xlabel(ax(3),'时间 (s)')
            caption(ax(3),'C    SAC   /   μ = 0.53，碰墙即停止','基线里程 (m)')
            legend(ax(3),[first post],labels,'Location','southoutside',...
                'Orientation','horizontal','Box','off')
            byDistance(ax(4),r.loose,r.reserve,'slip',180/pi,["原附着预算" "保守预算"],[10 15])
            caption(ax(4),'D    GP 竞速   /   同一弯的侧滑复查','质心侧偏角 (°)')
    end
    set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei UI')
    set(findall(fig,'Type','axes'),'FontSize',11,'GridAlpha',.13)
end

function byDistance(ax,a,b,name,scale,labels,window,station)
    if nargin<8, station = '基线里程 (m)'; end
    plot(ax,a.s,scale*a.(name),'LineWidth',1.8)
    plot(ax,b.s,scale*b.(name),'LineWidth',1.8)
    xlim(ax,window), xlabel(ax,station)
    key(ax,labels)
end

function key(ax,labels)
    legend(ax,labels,'Location','southoutside','Orientation','horizontal','Box','off')
end

function caption(ax,heading,y)
    title(ax,heading), ylabel(ax,y)
end

function scorecard(ax,t,methods,names,color)
    axis(ax,'off'), xlim(ax,[0 1]), ylim(ax,[0 10.7])
    text(ax,.09,10,'方法','FontWeight','bold')
    text(ax,.51,10,'首次','HorizontalAlignment','center','FontWeight','bold')
    text(ax,.82,10,'练习后','HorizontalAlignment','center','FontWeight','bold')
    for j = 1:9
        y = 10-j;
        text(ax,.09,y,names(j),'FontSize',10)
        for i = 1:2
            stage = ["first" "post"];
            b = t(t.mode==methods(j) & t.stage==stage(i),:);
            c = color(2,:);
            label = sprintf('%.2f',b.valid);
            if b.status~="finished"
                c = color(3,:);
                label = "碰墙";
                if b.status~="contact", label = "超时"; end
            end
            x = .2+.31*i;
            rectangle(ax,'Position',[x-.145 y-.425 .29 .85],...
                'FaceColor',.91*[1 1 1]+.09*c,'EdgeColor','none')
            text(ax,x,y,label,'Color',c,'HorizontalAlignment','center','FontSize',10)
        end
    end
    yline(ax,5.5,':')
end
