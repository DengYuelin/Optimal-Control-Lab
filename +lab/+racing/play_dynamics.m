function fig = play_dynamics(r,visible,filename,at)
    % PLAY_DYNAMICS   Examine the large steering reversal at 2.4 m/s.
    %   lab.racing.play_dynamics(r)                       Space / arrows / 0
    %   f = lab.racing.play_dynamics(r,'on','',.50);      start paused
    %   lab.racing.play_dynamics(r,'off','turn.mp4')      1/5 speed
    if nargin<2, visible = 'on'; end
    if nargin<3, filename = ''; end
    if nargin<4, at = []; end
    b = r.tests(4);
    a = b.data;
    frames = height(a);
    k = 1;
    playing = false;
    paused = false;
    exporting = strlength(filename)>0;
    if ~isempty(at)
        validateattributes(at,{'numeric'},{'scalar','finite','>=',0,'<=',a.time(end)})
        assert(~exporting,'Choose a frame or a movie.')
        [~,k] = min(abs(a.time-at));
    end
    [fig,h] = dashboard(a,b,r.q,visible,exporting);
    if exporting
        writer = VideoWriter(char(filename),'MPEG-4');
        writer.FrameRate = 20;
        writer.Quality = 95;
        open(writer)
        guard = onCleanup(@() close(writer));
        for j = 1:frames
            update(h,a,b,j)
            f = getframe(fig);
            writeVideo(writer,f.cdata(1:2*floor(end/2),1:2*floor(end/2),:))
        end
    else
        fig.WindowKeyPressFcn = @key;
        if ~isempty(at) || strcmpi(visible,'off')
            update(h,a,b,k)
        else
            play()
        end
    end
    if nargout==0 && strcmpi(visible,'off') && isgraphics(fig), delete(fig); end

    function play()
        playing = true;
        paused = false;
        while isgraphics(fig) && ~paused
            stamp = tic;
            update(h,a,b,k)
            drawnow
            if k>=frames || paused || ~isgraphics(fig), break; end
            pause(max(0,.05-toc(stamp)))
            if ~paused, k = k+1; end
        end
        playing = false;
    end

    function key(~,event)
        switch event.Key
            case 'space'
                if playing
                    paused = ~paused;
                else
                    if k==frames, k = 1; end
                    play()
                end
            case {'leftarrow','rightarrow','0'}
                paused = true;
                if strcmp(event.Key,'0')
                    [~,k] = min(abs(a.time-.5));
                else
                    k = min(frames,max(1,k+2*strcmp(event.Key,'rightarrow')-1));
                end
                update(h,a,b,k)
        end
    end
end

function [fig,h] = dashboard(a,b,q,visible,exporting)
    ink = [.07 .16 .28]; muted = [.32 .40 .51]; orange = [.85 .32 .06];
    blue = [.07 .36 .76]; green = [0 .51 .41]; gray = [.87 .90 .94];
    fig = figure('Name','2.4  |  Steering reversal','Color','w','NumberTitle','off',...
        'MenuBar','none','ToolBar','none','Visible',visible,'Position',[40 60 1220 680]);
    panel = axes(fig,'Position',[0 0 1 1],'Visible','off','XLim',[0 1],'YLim',[0 1]);
    text(panel,.04,.935,'2.4    前轮已经向右，车头还在向左转？','Color',ink,...
        'FontSize',19,'FontWeight','bold')
    h.clock = text(panel,.96,.935,'','Color',ink,'FontSize',15,'HorizontalAlignment','right');
    text(panel,.04,.835,'车身坐标系    /    车头朝右，向上为车辆左侧','Color',muted,'FontSize',12)
    h.message = text(panel,.04,.735,'','FontSize',15,'Color',ink,'FontWeight','bold');
    h.loads = text(panel,.04,.31,'','FontSize',12,'Color',blue);
    h.rates = text(panel,.04,.215,'','FontSize',13,'Color',ink,'FontWeight','bold');
    text(panel,.04,.135,'蓝色箭头为线性模型预测的轮胎力，绿色虚线为 INI 前轴速度方向。',...
        'FontSize',10.5,'Color',muted)
    hint = '空格  暂停或继续        方向键  每次 10 ms        按 0  回到 0.50 s';
    if exporting, hint = '0.50 s 时，留意前轮角和横摆角速度的符号。'; end
    text(panel,.04,.052,hint,'Color',muted,'FontSize',11)
    text(panel,.96,.052,'RCA2     /     2.4 m/s     /     ±0.32 rad     /     0.2×',...
        'Color',muted,'FontSize',11,'HorizontalAlignment','right')

    ax = axes(fig,'Position',[.03 .342 .43 .35]);
    hold(ax,'on'), axis(ax,'equal'), axis(ax,'off')
    xlim(ax,[-.24 .33]), ylim(ax,[-.14 .14])
    rectangle(ax,'Position',[-.186 -.086 .384 .172],'Curvature',.22,...
        'EdgeColor',gray,'LineWidth',1.5,'FaceColor',[.955 .968 .987])
    plot(ax,[-.2 .3],[0 0],':','Color',muted)
    plot(ax,[0 .045],[0 0],'>-','MarkerIndices',2,'Color',muted,'LineWidth',2)
    plot(ax,0,0,'o','MarkerFaceColor',ink,'Color',ink)
    text(ax,0,-.034,'质心','Color',muted,'HorizontalAlignment','center')
    plot(ax,-q.lr+[-.04 .04],[0 0],'Color',ink,'LineWidth',12)
    h.front = plot(ax,nan,nan,'Color',ink,'LineWidth',12);
    h.wheel = plot(ax,nan,nan,'Color',orange,'LineWidth',2.5);
    h.velocity = plot(ax,nan,nan,'--','Color',green,'LineWidth',2);
    h.frontForce = quiver(ax,q.lf,0,0,0,0,'Color',blue,'LineWidth',3,'MaxHeadSize',.65);
    h.rearForce = quiver(ax,-q.lr,0,0,0,0,'Color',blue,'LineWidth',3,'MaxHeadSize',.65);
    h.lf = q.lf;

    ax = axes(fig,'Position',[.55 .615 .405 .228]);
    hold(ax,'on'), grid(ax,'on')
    stairs(ax,a.time,rad2deg(a.command([1:end-1 end-1])),'--','Color',muted,'LineWidth',1.5)
    plot(ax,a.time,rad2deg(a.wheel),'Color',orange,'LineWidth',2.5)
    h.cursor1 = xline(ax,0,'Color',ink,'LineWidth',1.5);
    xlim(ax,[0 1.4]), ylim(ax,[-23 23])
    ylabel(ax,'前轮角 (°)')
    legend(ax,'转向指令','实际轮角','Location','northoutside','Orientation','horizontal','Box','off')
    ax = axes(fig,'Position',[.55 .202 .405 .244]);
    hold(ax,'on'), grid(ax,'on')
    plot(ax,a.time,a.yawRate,'Color',ink,'LineWidth',3)
    plot(ax,a.time,b.kinematic.yawRate,':','Color',orange,'LineWidth',2.1)
    plot(ax,a.time,b.linear.yawRate,'--','Color',blue,'LineWidth',2)
    h.cursor2 = xline(ax,0,'Color',ink,'LineWidth',1.5);
    xlim(ax,[0 1.4]), ylim(ax,[-3 3])
    ylabel(ax,'横摆角速度 (rad/s)'), xlabel(ax,'时间 (s)')
    legend(ax,'INI','运动学','线性动力学','Location','northoutside',...
        'Orientation','horizontal','Box','off')
    set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei UI')
    set(findall(fig,'Type','axes'),'FontSize',11,'GridAlpha',.14)
end

function update(h,a,b,k)
    d = a.wheel(k);
    v = atan2(a.vy(k)+h.lf*a.yawRate(k),a.vx(k));
    f = b.linear.force(k,:);
    h.clock.String = sprintf('t = %.2f s',a.time(k));
    h.message.String = sprintf('前轮角  %+.2f°      横摆角速度  %+.2f rad/s',rad2deg(d),a.yawRate(k));
    h.loads.String = sprintf('预测侧向力       前轴  %+.2f N        后轴  %+.2f N',f);
    h.rates.String = sprintf('预测横摆角速度    运动学 %+.2f    线性 %+.2f rad/s',...
        b.kinematic.yawRate(k),b.linear.yawRate(k));
    h.cursor1.Value = a.time(k);
    h.cursor2.Value = a.time(k);
    set(h.front,'XData',h.lf+[-.04 .04]*cos(d),'YData',[-.04 .04]*sin(d))
    set(h.wheel,'XData',h.lf+[0 .18]*cos(d),'YData',[0 .18]*sin(d))
    set(h.velocity,'XData',h.lf+[0 .18]*cos(v),'YData',[0 .18]*sin(v))
    set(h.frontForce,'UData',-.012*f(1)*sin(d),'VData',.012*f(1)*cos(d))
    h.rearForce.VData = .012*f(2);
end
