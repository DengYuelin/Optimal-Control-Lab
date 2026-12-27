function [fig,rgb] = replay(r,visible,filename,at)
    % REPLAY   Animate the two measured histories on one simulation clock.
    %   Set r.labels to the two controller names for a matched-speed INI pair.
    %   lab.racing.replay(r)                     space pauses, arrows seek
    %   lab.racing.replay(r,'off','race.mp4')    25 frames per simulated second
    %   [f,rgb] = lab.racing.replay(r,'off','',5)  inspect a frame at 5 s
    if nargin<2, visible = 'on'; end
    if nargin<3, filename = ''; end
    if nargin<4, at = []; end
    exporting = strlength(filename)>0;
    duration = max(arrayfun(@(a) a.t(end),r.runs));
    framePeriod = r.p.Ts;
    if isfield(r,'periods'), framePeriod = min(r.periods)/1000; end
    if ~isempty(at)
        validateattributes(at,{'numeric'},{'scalar','finite','>=',0,'<=',duration})
        assert(~exporting,'Select a time or a movie filename.')
    end
    [fig,h] = dashboard(r,visible);
    rgb = [];
    if exporting || strcmpi(visible,'off') || ~isempty(at)
        h.hint.String = '竖线  计分起点与弯向改变处      横虚线  转角限位';
    end
    if exporting
        writer = VideoWriter(char(filename),'MPEG-4');
        writer.FrameRate = 1/framePeriod;
        writer.Quality = 95;
        open(writer);
        guard = onCleanup(@() close(writer));
        % Include the last state even if it falls between controller ticks.
        for stampS = [0:framePeriod:duration-eps(duration),duration]
            if ~isgraphics(fig), break; end
            update(r,h,stampS,duration)
            writeVideo(writer,capture(fig))
        end
    elseif ~isempty(at) || strcmpi(visible,'off')
        if isempty(at), at = duration; end
        update(r,h,at,duration)
        if nargout>1, rgb = capture(fig); end
    else
        % Rendering can skip frames on slow machines. Physics never does.
        t = 0;
        paused = false;
        playing = false;
        fig.WindowKeyPressFcn = @key;
        play()
        if nargout>1 && isgraphics(fig), rgb = capture(fig); end
    end
    if nargout==0 && strcmpi(visible,'off') && isgraphics(fig), delete(fig); end

    function play()
        playing = true;
        while isgraphics(fig)
            stamp = tic;
            update(r,h,t,duration)
            drawnow
            if paused || t>=duration || ~isgraphics(fig), break; end
            pause(max(0,1/30-toc(stamp)))
            if ~paused, t = min(duration,t+toc(stamp)); end
        end
        playing = false;
    end

    function key(~,event)
        switch event.Key
            case 'space'
                if t>=duration, t = 0; end
                paused = playing && ~paused;
            case {'leftarrow','rightarrow'}
                paused = true;
                t = min(duration,max(0,t+framePeriod*(2*strcmp(event.Key,'rightarrow')-1)));
                update(r,h,t,duration)
            otherwise
                return
        end
        if ~playing && ~paused, play(); end
    end
end

function frame = capture(fig)
    f = getframe(fig);
    frame = f.cdata(1:2*floor(end/2),1:2*floor(end/2),:);
end

function [fig,h] = dashboard(r,visible)
    bg = [0.047 0.087 0.14];
    road = [0.087 0.153 0.219];
    ink = [0.93 0.96 1];
    muted = [0.65 0.73 0.81];
    edge = [0.19 0.26 0.34];
    colors = [0.21 0.88 0.78;1 0.61 0.26];
    timing = isfield(r,'periods');
    tracking = isfield(r,'labels');
    window = '2.1  |  RCA2  •  PID';
    if isfield(r,'matlab'), window = '2.2  |  MATLAB & INI'; end
    if timing, window = '2.3  |  RCA2  •  PID'; end
    if tracking, window = sprintf('2.5  |  RCA2  •  %s 与 %s',r.labels(1),r.labels(2)); end
    fig = figure('Name',window,'NumberTitle','off',...
        'Color',bg,'Visible',visible,'MenuBar','none','ToolBar','none',...
        'Units','pixels','Position',[55 70 1280 720],'Resize','off');
    font = 'Microsoft YaHei UI';
    page = panel(fig,[0 0 1280 720]);
    set(page,'XLim',[0 1280],'YLim',[0 720],'YDir','reverse','Visible','off')
    label = @(x,y,s,n,c,w) text(page,x,y,s,'Color',c,'Interpreter','none',...
        'FontName',font,'FontUnits','pixels','FontSize',n,'FontWeight',w);
    heading = '2.1    /    RCA2    弯道循迹';
    if isfield(r,'matlab'), heading = '2.2    /    同一 PID 的闭环对照'; end
    if timing, heading = '2.3    /    只改变控制周期'; end
    if tracking, heading = '2.5    /    同一目标车速下的循迹对照'; end
    label(34,35,heading,27,ink,'bold');
    h.ini = isfield(r,'matlab') || timing || tracking;
    if tracking
        subtitle = 'F1Tenth-INI    /    C++ 横向控制     ·     同一中线与纵向 PI     ·     放大图显示实际轮角';
    elseif h.ini
        subtitle = 'F1Tenth-INI    /    C++ PID     ·     放大图显示实际轮角     ·     碰墙时停车';
    else
        subtitle = '运动学自行车     ·     后轴沿中线行驶     ·     两次独立实验同步回放';
    end
    label(34,73,subtitle,16,muted,'normal');
    h.clock = label(1245,35,'',25,ink,'bold');
    h.clock.HorizontalAlignment = 'right';
    if tracking
        params = sprintf('目标车速   %.1f m/s       控制周期   %g ms',r.runs(1).vRef,1000*r.p.Ts);
    elseif timing
        params = sprintf('PID   %.1f  /  %.1f  /  %.1f       目标车速   %.1f m/s',r.p.pid,r.runs(1).vRef);
    else
        params = sprintf('PID   %.1f  /  %.1f  /  %.1f       控制周期   %g ms',r.p.pid,1000*r.p.Ts);
    end
    note = label(1245,73,params,16,muted,'normal');
    note.HorizontalAlignment = 'right';
    line(page,[34 1246],[100 100],'Color',edge,'LineWidth',1.2)
    line(page,[34 1246],[678 678],'Color',edge,'LineWidth',2)
    h.progress = line(page,[34 34],[678 678],'Color',colors(1,:),'LineWidth',2);
    label(34,700,'虚线为给定中线      /      28–44 m 计分      /      横向偏差向左为正',15,muted,'normal');
    h.hint = label(1246,700,'空格  暂停或重播      ←  →  逐拍查看',15,muted,'normal');
    h.hint.HorizontalAlignment = 'right';

    p = r.p;
    map = panel(fig,[34 61 548 548]);
    set(map,'Color',road,'XLim',[-17.82 -8.77],'YLim',[-2.92 6.13],...
        'DataAspectRatio',[1 1 1],'XTick',[],'YTick',[],'XColor',edge,'YColor',edge)
    % The line down the centre is a supplied path. Walls come from the map.
    xx = p.origin(1)+p.cell*((1:size(p.wall,2))-0.5);
    yy = p.origin(2)+p.cell*((1:size(p.wall,1))-0.5);
    levels = [0.5 0.5];
    contourf(map,xx,yy,double(p.wall),levels,'LineWidth',1,'EdgeColor',[.4 .51 .59])
    colormap(map,[road;0.225 0.31 0.39])
    for x = -17:-9, line(map,[x x],map.YLim,'Color',[.12 .19 .26]); end
    for y = -2:6, line(map,map.XLim,[y y],'Color',[.12 .19 .26]); end
    xy = p.xy;
    plot(map,xy(:,1),xy(:,2),'Color',[.25 .34 .43],'LineWidth',6)
    plot(map,xy(:,1),xy(:,2),'--','Color',ink,'LineWidth',1.4)
    places = [p.s0 28 34.7 44];
    names = ["起点","计分起点","换向弯","终点"];
    q = interp1(p.s,xy,places);
    off = [-.53 -.52;-.55 -.56;-.54 .55;-.55 .53];
    for j = 1:4
        [~,k] = min(abs(p.s-places(j)));
        normal = [-p.tan(k,2) p.tan(k,1)];
        bar = q(j,:)+[-.22;.22]*normal;
        line(map,bar(:,1),bar(:,2),'Color',muted,'LineWidth',1.5)
        text(map,q(j,1)+off(j,1),q(j,2)+off(j,2),names(j),...
             'Color',ink,'FontName',font,'FontUnits','pixels','FontSize',15);
    end

    for j = 1:2
        x = 628+(j-1)*326;
        a = r.runs(j);
        c = colors(j,:);
        name = sprintf('目标  %.1f m/s',a.vRef);
        if timing, name = sprintf('%g ms    /    %g Hz',r.periods(j),1000/r.periods(j)); end
        if tracking, name = r.labels(j); end
        label(x,133,name,21,c,'bold');
        h.values(j) = label(x,168,'',16,ink,'normal');
        h.detail(j) = label(x,196,'',15,muted,'normal');
        h.trail(j) = line(map,nan,nan,'Color',c,'LineWidth',2.5);
        h.car(j) = vehicle(map,p,c);
        % An enlarged, body-fixed view makes rapid steering changes visible.
        inset = panel(fig,[890+(j-1)*322 509 55 104]);
        set(inset,'Visible','off','XLim',[-.15 .15],'YLim',[-.16 .407],...
            'DataAspectRatio',[1 1 1])
        h.closeup(j) = vehicle(inset,p,c);
        h.closeup(j).root.Matrix = makehgtform('zrotate',pi/2);
    end
    % The three plots share centreline station. The cars on the left share time.
    titles = ["横向偏差  /  cm","前轮转角  /  °","纵向速度  /  m/s"];
    limits = [-3 3;-29 29;0 2.8];
    ticks = {[-2 0 2],[-25 0 25],[0 1.2 2.4]};
    if h.ini
        limits(1,:) = [-100 100];
        ticks{1} = [-80 0 80];
        titles(2) = "前轮转角  /  °      细线为指令，粗线为实际轮角";
    end
    if tracking
        % A pair of successful controllers can differ by only a few cm.
        peak = 100*max(abs(vertcat(r.runs.ey)));
        scale = max(2,ceil(1.1*peak/2)*2);
        limits(1,:) = [-scale scale];
        ticks{1} = [-scale/2 0 scale/2];
    end
    for i = 1:3
        y = 231+(i-1)*136;
        label(629,y,titles(i),16,ink,'bold');
        ax = panel(fig,[679 720-y-109 555 90]);
        set(ax,'Color',bg,'XColor',muted,'YColor',muted,'FontName',font,...
            'FontUnits','pixels','FontSize',14,'XLim',[p.s0 p.grid(end)],...
            'YLim',limits(i,:),'YTick',ticks{i},'XTick',24:2:44,...
            'GridColor',muted,'GridAlpha',0.15,'TickLength',[0 0])
        grid(ax,'on')
        if i<3, ax.XTickLabel = {}; end
        xline(ax,28,'-','Color',[0.42 .5 .59])
        xline(ax,34.7,':','Color',[0.6 .67 .74],'LineWidth',1.2)
        if i==2
            yline(ax,rad2deg(p.steer),'--','Color',[.64 .37 .2]);
        end
        for j = 2:-1:1
            a = r.runs(j);
            if i==2
                [sx,sy] = stairs(a.s,rad2deg(a.U([1:end end],1)));
                h.steer{j} = [sx sy];
            end
            h.curve(i,j) = line(ax,nan,nan,'LineWidth',1.25,'Color',colors(j,:));
            if h.ini && i==2
                set(h.curve(i,j),'LineWidth',0.8,'Color',.6*colors(j,:))
                h.actual(j) = line(ax,nan,nan,'LineWidth',1.9,'Color',colors(j,:));
            end
            h.dot(i,j) = line(ax,nan,nan,'Marker','o','MarkerSize',5,...
                'MarkerEdgeColor',colors(j,:),'MarkerFaceColor',colors(j,:));
        end
    end
    label(898,651,'中线弧长  s  /  m',15,muted,'normal');
end

function ax = panel(fig,pos)
    ax = axes('Parent',fig,'Units','normalized','Position',pos./[1280 720 1280 720]);
    hold(ax,'on')
    disableDefaultInteractivity(ax)
    ax.Toolbar = [];
end

function car = vehicle(ax,p,color)
    % Top view, rear axle at local x=0. The front wheels rotate with delta.
    root = hgtransform('Parent',ax);
    car.root = root;
    body = [.035 .062 .10];
    rect = @(parent,x,y,l,w,c) patch('Parent',parent,'FaceColor',c,'EdgeColor','none',...
        'XData',x+l*[-.5 .5 .5 -.5],'YData',y+w*[-.5 -.5 .5 .5]);
    rect(root,p.lr,0,p.length+.025,p.width+.025,body);
    rect(root,p.lr,0,p.length,p.width,color);
    rect(root,p.lr-.014,0,.125,.144,body);
    rect(root,p.lr+.045,0,.028,.144,[.56 .74 .83]);
    rect(root,p.lr+.176,0,.02,.147,[1 1 1]);
    rect(root,-.062,0,.028,.208,body);
    for k = 1:2
        y = (2*k-3)*.086;
        rect(root,0,y,.082,.038,body);
        car.front(k) = hgtransform('Parent',root);
        rect(car.front(k),0,0,.089,.046,body);
        rect(car.front(k),0,0,.07,.018,[.91 .97 1]);
    end
    line('Parent',root,'XData',0,'YData',0,'Marker','.',...
        'MarkerSize',6,'Color',body)
end

function update(r,h,t,duration)
    h.clock.String = sprintf('%.2f   /   %.2f s',t,duration);
    h.progress.XData = [34 34+1212*t/duration];
    for j = 1:2
        a = r.runs(j);
        k = min(1+floor(t/r.p.dt+1e-8),numel(a.t));
        z = a.X(k,:);
        d = a.actual(k);
        h.car(j).root.Matrix = makehgtform('translate',[z(1:2) 0],'zrotate',z(3));
        for f = 1:2
            wheel = makehgtform('translate',[r.p.L (2*f-3)*.086 0],'zrotate',d);
            h.car(j).front(f).Matrix = wheel;
            h.closeup(j).front(f).Matrix = wheel;
        end
        % Retire the earlier finisher so it cannot hide the other car.
        if k==numel(a.t) && a.t(end)<duration && a.status=="finished"
            h.car(j).root.Visible = 'off';
            h.trail(j).Visible = 'off';
        else
            h.car(j).root.Visible = 'on';
            h.trail(j).Visible = 'on';
        end
        ii = max(1,k-90):k;
        if h.ini, ii = 1:k; end
        set(h.trail(j),'XData',a.X(ii,1),'YData',a.X(ii,2))
        if k==numel(a.t)
            b = r.summary(j,:);
            state = "已完成";
            if a.status~="finished", state = "未完成"; end
            if h.ini
                if a.status=="contact", state = "碰墙"; end
                h.values(j).String = sprintf('%s    %.2f s    进度 %.2f m',state,a.t(end),a.s(end));
                h.detail(j).String = sprintf('全程转角饱和 %d / %d 拍',b.saturated,b.ticks);
            else
                h.values(j).String = sprintf('%s    %.2f s    RMS %.2f cm',state,a.t(end),b.rmsCm);
                h.detail(j).String = sprintf('峰值 %.2f cm    转角饱和 %d / %d 拍',b.peakCm,b.saturated,b.ticks);
            end
        else
            h.values(j).String = sprintf('纵向速度 %.2f m/s     进度 %.2f m',z(4),a.s(k));
            h.detail(j).String = sprintf('偏差 %+.2f cm    前轮 %+.1f°',100*a.ey(k),rad2deg(d));
        end
        set(h.curve(1,j),'XData',a.s(1:k),'YData',100*a.ey(1:k))
        if h.ini
            set(h.actual(j),'XData',a.s(1:k),'YData',rad2deg(a.actual(1:k)))
        end
        m = 2*k-1;
        set(h.curve(2,j),'XData',h.steer{j}(1:m,1),'YData',h.steer{j}(1:m,2))
        set(h.curve(3,j),'XData',a.s(1:k),'YData',a.X(1:k,4))
        values = [100*a.ey(k) rad2deg(d) z(4)];
        for i = 1:3
            set(h.dot(i,j),'XData',a.s(k),'YData',values(i))
        end
    end
end
