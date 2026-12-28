function fig = replay_traffic(first,second,at,visible)
    % REPLAY_TRAFFIC   Compare two traffic decisions on one physical clock.
    % lab.racing.replay_traffic(r.runs{5},r.runs{6},.80) % pause at withdrawal
    % Space toggles playback. Arrows step one command, Home/End jump.
    if nargin<3, at = []; end
    if nargin<4, visible = 'on'; end
    assert(first.scene==second.scene,'lab:TrafficPair','Select two runs of the same scene.')
    runs = {first,second};
    duration = max(first.t(end),second.t(end));
    if ~isempty(at)
        validateattributes(at,{'numeric'},{'scalar','real','finite','>=',0,'<=',duration})
    end
    road = lab.racing.traffic_scene(first.scene,0);
    grid = road.grid;
    p = road.p;
    navy = [.09 .20 .30];
    colors = [.76 .27 .12;0 .44 .41];
    fig = figure('Name','Optimal Control Lab | Two-car replay','NumberTitle','off',...
        'Color','w','Visible',visible,'Position',[70 55 1100 720]);
    layout = tiledlayout(fig,3,1,'TileSpacing','compact','Padding','compact');
    title(layout,'Ego vs. leader    /    Space to play or pause    /    Arrows to step 40 ms',...
        'Color',navy,'FontSize',14)
    ax = gobjects(2,1);
    cars = gobjects(2,2);
    trace = gobjects(2,1);
    caption = gobjects(2,1);
    for j = 1:2
        ax(j) = nexttile(layout);
        imagesc(ax(j),grid.x,grid.y,double(~grid.free))
        colormap(ax(j),[.96 .97 .98;.72 .77 .81])
        axis(ax(j),'xy','equal')
        hold(ax(j),'on')
        plot(ax(j),road.rows(:,2),road.rows(:,3),'--','Color',[.59 .65 .70])
        trace(j) = plot(ax(j),NaN,NaN,'LineWidth',1.5,'Color',colors(j,:));
        cars(j,1) = body(ax(j),colors(j,:),p);
        cars(j,2) = body(ax(j),navy,p);
        caption(j) = title(ax(j),'','Color',colors(j,:),'FontSize',12);
        ylabel(ax(j),'y (m)')
        set(ax(j),'TickDir','out','Box','off','YLim',[-1.14 .86])
    end
    chart = nexttile(layout);
    hold(chart,'on')
    for j = 1:2
        a = runs{j};
        plot(chart,a.t,a.gap,'LineWidth',1.8,'Color',colors(j,:),'DisplayName',a.mode)
    end
    xlim(chart,[0 duration])
    yline(chart,0,':','HandleVisibility','off')
    cursor = xline(chart,0,'Tag','TrafficTime','Color',navy,'LineWidth',1.5,'HandleVisibility','off');
    xlabel(chart,'Time (s)'), ylabel(chart,'Body clearance (m)')
    legend(chart,'Location','northeast','Box','off')
    set(chart,'TickDir','out','YGrid','on')
    paused = true;
    t = 0;
    if ~isempty(at), t = at; end
    fig.WindowKeyPressFcn = @key;
    displayAt()
    if isempty(at) && strcmpi(visible,'on'), play(); end

    function displayAt()
        cursor.Value = t;
        for i = 1:2
            trial = runs{i};
            k = find(trial.t<=t+1e-8,1,'last');
            now = trial.t(k);
            % Freeze both cars together on contact, including the leader.
            pos = [trial.X(k,1:3);trial.leader(k,1:3)];
            for b = 1:2
                cars(i,b).Matrix = makehgtform('translate',[pos(b,1:2) 0],'zrotate',pos(b,3));
            end
            xlim(ax(i),mean(pos(:,1))+[-5.4 5.4])
            set(trace(i),'XData',trial.X(1:k,1),'YData',trial.X(1:k,2))
            tick = find(trial.ticks.t<=now+1e-8,1,'last');
            state = trial.ticks.action(tick);
            if k==numel(trial.t), state = trial.status; end
            caption(i).String = sprintf('%s    |    %.2f s    |    %s    |    %.2f m/s    |    gap %+.3f m',...
                trial.mode,now,state,trial.X(k,4),trial.gap(k));
        end
    end

    function play()
        paused = false;
        if t>=duration, t = 0; end
        while isgraphics(fig) && ~paused
            start = tic;
            displayAt()
            drawnow
            if paused || ~isgraphics(fig) || t>=duration, break; end
            pause(max(0,1/30-toc(start)))
            if ~paused, t = min(duration,t+toc(start)); end
        end
        paused = true;
    end

    function key(~,event)
        switch event.Key
            case 'space'
                if paused, play(); else, paused = true; end
            case {'leftarrow','rightarrow','home','end'}
                paused = true;
                switch event.Key
                    case 'home'
                        t = 0;
                    case 'end'
                        t = duration;
                    case 'leftarrow'
                        t = max(0,p.Ts*floor(t/p.Ts-1e-7));
                    otherwise
                        t = min(duration,p.Ts*floor(t/p.Ts+1+1e-7));
                end
                displayAt()
        end
    end
end

function group = body(ax,color,p)
    % Actual scoring rectangle, referenced to the rear axle.
    group = hgtransform('Parent',ax);
    patch('Parent',group,'XData',p.lr+[-1 1 1 -1]*p.length/2,...
        'YData',[-1 -1 1 1]*p.width/2,'FaceColor',color,'EdgeColor',color);
    line('Parent',group,'XData',p.lr+[.12 .12],'YData',[-.07 .07],'Color','w','LineWidth',2);
end
