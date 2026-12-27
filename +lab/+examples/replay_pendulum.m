function fig = replay_pendulum(r,visible)
    % REPLAY_PENDULUM   Inspect two to four recorded swings on one clock.
    % [r,fig] = chapter1_05(); lab.examples.replay_pendulum(r)
    % Rows of theta are unwrapped angles in rad. Zero points down.
    % Drag the slider to pause and select a sample. Play restarts at the end.
    if nargin < 2, visible = get(groot,'DefaultFigureVisible'); end
    t = r.replay.t;
    theta = r.replay.theta;
    labels = string(r.replay.labels);
    validateattributes(t,{'double'},{'row','finite','real','increasing'})
    validateattributes(theta,{'double'},{'2d','finite','real','ncols',numel(t)})
    n = size(theta,1);
    N = numel(t);
    assert(N>=2 && n>=2 && n<=4 && numel(labels)==n,'lab:ReplaySize',...
        'Use at least two samples and one label for each of 2-4 swings.')

    navy = [0.09 0.20 0.30];
    colors = [0.76 0.27 0.12; 0.00 0.44 0.41; navy; 0.38 0.36 0.67];
    fig = figure('Name','Optimal Control Lab | Pendulum replay','NumberTitle','off',...
        'Color','w','Visible',visible,'MenuBar','none','ToolBar','none',...
        'Units','pixels','Position',[60 70 300*n+40 425]);
    rod = gobjects(n,1);
    bob = gobjects(n,1);
    angleText = gobjects(n,1);
    ring = linspace(0,2*pi,201);
    for i = 1:n
        left = (i-1)/n;
        ax = axes(fig,'Position',[left+0.01 0.27 1/n-0.02 0.62],...
            'XLim',[-1.14 1.14],'YLim',[-1.14 1.14],'DataAspectRatio',[1 1 1],...
            'Visible','off');
        line(ax,sin(ring),-cos(ring),'Color',[0.85 0.89 0.93],'LineWidth',1.2)
        line(ax,[0 0],[-1 1],'Color',[0.72 0.77 0.82],'LineStyle',':')
        rod(i) = line(ax,[0 0],[0 -1],'Color',colors(i,:),'LineWidth',3);
        line(ax,0,0,'Marker','o','MarkerFaceColor',navy,'MarkerEdgeColor','w','MarkerSize',9)
        bob(i) = line(ax,0,-1,'Marker','o','MarkerFaceColor',colors(i,:),...
            'MarkerEdgeColor','w','MarkerSize',18,'Tag',sprintf('bob%d',i));
        uicontrol(fig,'Style','text','Units','normalized','Position',[left 0.88 1/n 0.08],...
            'String',labels(i),'BackgroundColor','w','ForegroundColor',colors(i,:),...
            'FontSize',12,'FontWeight','bold');
        angleText(i) = uicontrol(fig,'Style','text','Units','normalized',...
            'Position',[left 0.18 1/n 0.08],'BackgroundColor','w',...
            'ForegroundColor',navy,'FontSize',11);
    end

    button = uicontrol(fig,'Style','pushbutton','Units','normalized',...
        'Position',[0.03 0.05 0.14 0.09],'String','Play','Tag','play',...
        'FontSize',11,'ForegroundColor',navy,'Callback',@toggle);
    slider = uicontrol(fig,'Style','slider','Units','normalized',...
        'Position',[0.20 0.07 0.53 0.05],'Min',1,'Max',N,'Value',1,...
        'SliderStep',[1 min(10,N-1)]/(N-1),'Tag','frame','Callback',@seek);
    stamp = uicontrol(fig,'Style','text','Units','normalized',...
        'Position',[0.74 0.05 0.25 0.075],'Tag','time','BackgroundColor','w',...
        'ForegroundColor',navy,'FontSize',10);
    ticker = [];
    startTime = 0;
    watch = [];
    fig.DeleteFcn = @release;
    show(1)

    function show(k)
        slider.Value = k;
        stamp.String = sprintf('%.3f / %.3f s',t(k),t(end));
        for j = 1:n
            a = theta(j,k);
            set(rod(j),'XData',[0 sin(a)],'YData',[0 -cos(a)])
            set(bob(j),'XData',sin(a),'YData',-cos(a))
            angleText(j).String = sprintf('%+.3f rad',a);
        end
    end

    function seek(~,~)
        if ~isempty(ticker), stop(ticker); end
        show(round(slider.Value))
        button.String = 'Play';
        if slider.Value==N, button.String = 'Replay'; end
    end

    function toggle(~,~)
        if isempty(ticker)
            ticker = timer('ExecutionMode','fixedRate','Period',0.03,...
                'BusyMode','drop','TimerFcn',@advance);
        elseif strcmp(ticker.Running,'on')
            seek([],[])
            return
        end
        if slider.Value==N, show(1); end
        startTime = t(slider.Value);
        button.String = 'Pause';
        watch = tic;
        start(ticker)
    end

    function advance(~,~)
        % Wall time selects a recorded frame, even if rendering falls behind.
        k = find(t<=startTime+toc(watch),1,'last');
        show(k)
        if k==N, seek([],[]); end
    end

    function release(~,~)
        if ~isempty(ticker) && isvalid(ticker)
            stop(ticker)
            delete(ticker)
        end
    end
end
