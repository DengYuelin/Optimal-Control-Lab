function [fig,rgb] = replay_benchmark(pair,visible,filename,at)
    % REPLAY_BENCHMARK   Two logged INI runs on one simulation clock, lessons 2.7–2.20 and 3.1.
    %   lab.racing.replay_benchmark(pair)                   % Space / arrows
    %   lab.racing.replay_benchmark(pair,'off','run.mp4')   % 25 fps
    %   [f,rgb] = lab.racing.replay_benchmark(pair,'off','',3.2)
    % pair.route = [s x y psi kappa left right eyRef epsiRef vRef wheelRef].
    % pair.runs = {logA,logB}, pair.labels and pair.status contain two strings.
    if nargin<2, visible = 'on'; end
    if nargin<3, filename = ''; end
    if nargin<4, at = []; end
    assert(iscell(pair.runs) && numel(pair.runs)==2 && numel(pair.labels)==2 && ...
        numel(pair.status)==2,'Expected two logs, labels and outcomes.')
    route = pair.route;
    assert(size(route,2)==11 && size(route,1)>2 && all(isfinite(route),'all') && ...
        all(diff(route(:,1))>0) && all(route(:,6:7)>0,'all'),'Invalid route.')
    for j = 1:2
        a = pair.runs{j};
        data = a{:,{'t','s','v','wheel','xCG','yCG','yaw','late'}};
        assert(height(a)>=2 && a.t(1)==0 && all(diff(a.t)>0) && ...
            all(isfinite(data),'all'),'Invalid state or clock in the trial log.')
        runs(j).time = a.t; %#ok<AGROW>
        runs(j).xy = [a.xCG a.yCG]; %#ok<AGROW>
        runs(j).yaw = a.yaw; %#ok<AGROW>
        runs(j).signals = [a.v rad2deg(a.wheel) a.s-a.s(1)]; %#ok<AGROW>
        runs(j).late = cumsum(a.late); %#ok<AGROW>
        runs(j).status = string(pair.status(j)); %#ok<AGROW>
    end
    duration = max(runs(1).time(end),runs(2).time(end));
    exporting = strlength(filename)>0;
    period = .04;
    if ~isempty(at)
        validateattributes(at,{'numeric'},{'scalar','real','finite','>=',0,'<=',duration})
        assert(~exporting,'Select a time or a movie filename.')
    end
    [fig,h] = dashboard(pair,runs,duration,visible,exporting);
    rgb = [];
    t = 0;
    paused = false;
    playing = false;
    if exporting
        writer = VideoWriter(char(filename),'MPEG-4');
        writer.FrameRate = 1/period;
        writer.Quality = 95;
        open(writer)
        guard = onCleanup(@() close(writer));
        for stamp = [0:period:duration-1e-8 duration]
            if ~isgraphics(fig), break; end
            update(runs,h,stamp,duration)
            writeVideo(writer,capture(fig))
        end
    else
        fig.WindowKeyPressFcn = @key;
        if ~isempty(at) || strcmpi(visible,'off')
            t = at;
            if isempty(t), t = duration; end
            update(runs,h,t,duration)
        else
            play()
        end
        if nargout>1 && isgraphics(fig), rgb = capture(fig); end
    end
    if nargout==0 && strcmpi(visible,'off') && isgraphics(fig), delete(fig); end

    function play()
        playing = true;
        paused = false;
        while isgraphics(fig) && ~paused
            start = tic;
            update(runs,h,t,duration)
            drawnow
            if t>=duration || paused || ~isgraphics(fig), break; end
            pause(max(0,1/30-toc(start)))
            if ~paused, t = min(duration,t+toc(start)); end
        end
        playing = false;
    end

    function key(~,event)
        switch event.Key
            case 'space'
                if playing
                    paused = ~paused;
                else
                    if t>=duration, t = 0; end
                    play()
                end
            case {'leftarrow','rightarrow','home','end'}
                paused = true;
                switch event.Key
                    case 'home'
                        t = 0;
                    case 'end'
                        t = duration;
                    case 'leftarrow'
                        t = max(0,period*floor(t/period-1e-7));
                    otherwise
                        t = min(duration,period*floor(t/period+1+1e-7));
                end
                update(runs,h,t,duration)
        end
    end
end

function frame = capture(fig)
    f = getframe(fig);
    frame = f.cdata(1:2*floor(end/2),1:2*floor(end/2),:);
end

function [fig,h] = dashboard(pair,runs,duration,visible,exporting)
    bg = [.047 .087 .14];
    road = [.16 .23 .32];
    muted = [.65 .74 .82];
    ink = [.93 .96 1];
    edge = [.26 .34 .43];
    colors = [.23 .88 .79;1 .63 .24];
    font = 'Microsoft YaHei UI';
    fig = figure('Name',sprintf('%s  |  RCA2',pair.lesson),'Color',bg,...
        'Visible',visible,'MenuBar','none','ToolBar','none','NumberTitle','off',...
        'Units','pixels','Position',[55 70 1280 720],'Resize','off');
    page = panel(fig,[0 0 1280 720]);
    set(page,'XLim',[0 1280],'YLim',[0 720],'YDir','reverse','Visible','off')
    label = @(x,y,s,n,c,w) text(page,x,y,s,'Color',c,'Interpreter','none',...
        'FontName',font,'FontUnits','pixels','FontSize',n,'FontWeight',w);
    r = pair.route;
    loop = norm(r(1,2:3)-r(end,2:3))<1e-5;
    if loop
        guide = '地图基线';
        heading = sprintf('整圈对照    /    %.1f m',r(end,1)-r(1,1));
    else
        guide = '给定中线';
        heading = 'S 弯对照    /    24–44 m';
    end
    label(34,34,sprintf('%s    /    RCA2    %s',pair.lesson,heading),26,ink,'bold');
    label(34,71,'F1Tenth-INI     ·     同一时钟回放     ·     彩色轨迹为真实质心位置，车辆图标已放大',16,muted,'normal');
    h.clock = label(1246,34,'',25,ink,'bold');
    h.clock.HorizontalAlignment = 'right';
    textRight = label(1246,71,'40 ms   /   C++ 控制周期',16,muted,'normal');
    textRight.HorizontalAlignment = 'right';
    line(page,[34 1246],[100 100],'Color',edge,'LineWidth',1.2)
    h.progress = line(page,[34 34],[678 678],'Color',colors(1,:),'LineWidth',2);
    label(34,700,sprintf('虚线为%s     /     进度按后轴投影计算     /     停车处保留末帧',guide),15,muted,'normal');
    hint = '空格  暂停或重播      ←  →  逐拍      Home / End  首尾';
    if exporting, hint = '细线为完整记录，亮线为当前进度'; end
    textRight = label(1246,700,hint,15,muted,'normal');
    textRight.HorizontalAlignment = 'right';

    % Fit the full route plus boundary table and draw the physical RCA2 walls.
    % A ribbon obtained by joining successive outer normals can fold at hairpins.
    xy = r(:,2:3);
    normal = [-sin(r(:,4)) cos(r(:,4))];
    left = xy+normal.*r(:,6);
    right = xy-normal.*r(:,7);
    bounds = [left;right;runs(1).xy;runs(2).xy];
    mid = (max(bounds)+min(bounds))/2;
    pitch = max((max(bounds)-min(bounds))./[520 336]); % metres per display pixel
    map = panel(fig,[34 80 600 416]);
    set(map,'Color',[.075 .127 .19],'XLim',mid(1)+pitch*[-300 300],...
        'YLim',mid(2)+pitch*[-208 208],'DataAspectRatio',[1 1 1],...
        'XTick',[],'YTick',[],'XColor',edge,'YColor',edge)
    carMap = lab.racing.scenario();
    xx = carMap.origin(1)+carMap.cell*((1:size(carMap.wall,2))-.5);
    yy = carMap.origin(2)+carMap.cell*((1:size(carMap.wall,1))-.5);
    image(map,'XData',xx([1 end]),'YData',yy([1 end]),'CData',1+double(carMap.wall))
    colormap(map,[road;.075 .127 .19])
    contour(map,xx,yy,double(carMap.wall),[.5 .5],'LineWidth',1,'LineColor',[.38 .48 .58])
    plot(map,xy(:,1),xy(:,2),'--','Color',[.58 .65 .74],'LineWidth',1)
    gates = [24 44];
    if loop, gates = 0; end
    for s = gates
        p = interp1(r(:,1),[left right],s);
        plot(map,p([1 3]),p([2 4]),'Color',ink,'LineWidth',2)
    end
    for j = 1:2
        x = 34+(j-1)*305;
        c = colors(j,:);
        title = label(x,128,sprintf('%c    %s',64+j,pair.labels(j)),20,c,'bold');
        while title.Extent(3)>292 && title.FontSize>12
            title.FontSize = title.FontSize-1;
        end
        h.readout(j) = label(x,165,'',16,ink,'normal');
        h.status(j) = label(x,192,'',15,muted,'normal');
        h.trace(j) = line(map,nan,nan,'Color',c,'LineWidth',1.9);
        if j==2, h.trace(j).LineStyle = '--'; end
    end
    % Leader labels stay separated when both cars occupy the same position.
    for j = 1:2
        c = colors(j,:);
        h.vehicle(j) = vehicle(map,c,bg);
        h.offset(j,:) = (3-2*j)*pitch*[18 24];
        h.stalk(j) = line(map,nan,nan,'Color',c,'LineWidth',1);
        h.tag(j) = text(map,0,0,char(64+j),'Color',bg,'FontName',font,...
            'FontUnits','pixels','FontSize',14,'FontWeight','bold',...
            'HorizontalAlignment','center','VerticalAlignment','middle',...
            'Margin',2,'BackgroundColor',c);
    end
    % The two enlarged symbols nest when the observed trajectories coincide.
    h.mag = max(1.15,56*pitch)*[1.24 .90];
    sig = vertcat(runs.signals);
    vMax = max(1,ceil(2*max(sig(:,1)))/2);
    finish = 20;
    if loop, finish = r(end,1); end
    limits = [min(-.1,min(sig(:,1))-.05) vMax+.1; -30 30; ...
        min(-.01*finish,min(sig(:,3))-.1) max(finish,max(sig(:,3)))+.015*finish];
    names = ["纵向速度   /   m/s" "实际前轮角   /   °" "相对起点的进度 Δs   /   m"];
    for i = 1:3
        y = 127+(i-1)*177;
        label(671,y,names(i),17,ink,'bold');
        ax = panel(fig,[710 720-y-151 531 127]);
        set(ax,'Color',bg,'XColor',muted,'YColor',muted,'FontName',font,...
            'FontUnits','pixels','FontSize',14,'XLim',[0 duration],...
            'YLim',limits(i,:),'GridColor',muted,'GridAlpha',.16,'TickLength',[0 0])
        grid(ax,'on')
        if i<3, ax.XTickLabel = {}; end
        for j = 1:2
            plot(ax,runs(j).time,runs(j).signals(:,i),'LineWidth',1,...
                'Color',.26*colors(j,:)+.74*bg)
        end
        h.cursor(i) = line(ax,[0 0],limits(i,:),'LineWidth',1,'Color',muted);
        for j = 1:2
            c = colors(j,:);
            style = '-';
            if j==2, style = '--'; end
            h.curve(i,j) = line(ax,nan,nan,'Color',c,'LineStyle',style,'LineWidth',1.6);
            h.dot(i,j) = line(ax,nan,nan,'Marker','o','MarkerSize',5,...
                'MarkerFaceColor',c,'Color',c);
        end
    end
    label(914,664,'仿真时间   /   s',15,muted,'normal');
end

function ax = panel(fig,pos)
    ax = axes('Parent',fig,'Units','normalized','Position',pos./[1280 720 1280 720]);
    hold(ax,'on')
    disableDefaultInteractivity(ax)
    ax.Toolbar = [];
end

function car = vehicle(ax,color,dark)
    % The body origin follows the CG, not the projected rear axle.
    car = hgtransform('Parent',ax);
    shape = @(x,y,c) patch('Parent',car,'XData',x,'YData',y,'FaceColor',c,'EdgeColor','none');
    shape([-.23 -.23 .15 .23 .15],[-.13 .13 .13 0 -.13],dark)
    shape([-.20 -.20 .14 .21 .14],[-.10 .10 .10 0 -.10],color)
    shape([-.096 -.096 .037 .037],[-.068 .068 .068 -.068],dark)
    shape([.103 .103 .129 .129],[-.070 .070 .070 -.070],[1 1 1])
end

function update(runs,h,t,duration)
    h.clock.String = sprintf('%.2f   /   %.2f s',t,duration);
    h.progress.XData = [34 34+1212*t/duration];
    for i = 1:3, h.cursor(i).XData = [t t]; end
    for j = 1:2
        a = runs(j);
        k = find(a.time<=t+1e-8,1,'last');
        z = a.xy(k,:);
        h.vehicle(j).Matrix = makehgtform('translate',[z 0],'zrotate',a.yaw(k),'scale',h.mag(j));
        set(h.trace(j),'XData',a.xy(1:k,1),'YData',a.xy(1:k,2))
        tag = z+h.offset(j,:);
        set(h.stalk(j),'XData',[z(1) tag(1)],'YData',[z(2) tag(2)])
        h.tag(j).Position = [tag 0];
        h.readout(j).String = sprintf('%.2f m/s     %+.1f°     进度 %.1f m',a.signals(k,:));
        if k<numel(a.time)
            state = "行驶中";
        else
            switch a.status
                case "finished", state = "已完成";
                case "contact", state = "碰墙";
                case "outside", state = "越界";
                case "budget", state = "预算用尽";
                case "timeout", state = "超时";
                otherwise, state = "终止";
            end
        end
        h.status(j).String = sprintf('%s   %.2f s      迟到 %d 拍',state,a.time(k),a.late(k));
        for i = 1:3
            set(h.curve(i,j),'XData',a.time(1:k),'YData',a.signals(1:k,i))
            set(h.dot(i,j),'XData',a.time(k),'YData',a.signals(k,i))
        end
    end
end
