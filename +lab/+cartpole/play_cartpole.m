function [fig,frame] = play_cartpole(X,U,dt,obj,options)
    % PLAY_CARTPOLE   Replay a cart-pole rollout, inspect one time or export MP4.
    %   play_cartpole(X,U,dt,obj) replays N states (4-by-N) and N-1 commands.
    %   obj.l is the actual pole length. The pole angle starts at zero DOWN.
    %
    %   opt.Z = Z;                       % 4-by-N raw measurements (optional)
    %   opt.disturbance = 2;             % external force, N, scalar or 1-by-(N-1)
    %   opt.processKick = kicks;         % actuator force noise, same units/size
    %   opt.title = 'GP-iLQG swing-up';
    %   opt.speed = 2; opt.fps = 30;     % 2x playback, 30 frames per video second
    %   opt.filename = 'swing.mp4'; opt.visible = 'off';
    %   play_cartpole(X,U,dt,obj,opt)
    %
    %   For a still, omit filename and set opt.time to seconds of simulation.
    %   [fig,rgb] = play_cartpole(X,U,dt,obj,opt); imwrite(rgb,'swing.png');
    %   delete(fig)                        % when done inspecting a hidden figure
    %
    %   The animation reads recorded data. It never samples random noise or
    %   alters the dynamics. State noise in metres or radians is NOT a force.
    if nargin < 5, options = struct; end
    if ~isfield(options,'Z'),           options.Z = []; end
    if ~isfield(options,'disturbance'), options.disturbance = 0; end
    if ~isfield(options,'processKick'), options.processKick = 0; end
    if ~isfield(options,'title'),       options.title = 'Cart-pole swing-up'; end
    if ~isfield(options,'speed'),       options.speed = 1; end
    if ~isfield(options,'fps'),         options.fps = 30; end
    if ~isfield(options,'visible'),     options.visible = 'on'; end
    if ~isfield(options,'time'),        options.time = []; end
    if ~isfield(options,'filename'),    options.filename = ''; end

    N = size(X,2);
    validateattributes(X,{'numeric'},{'real','finite','nrows',4,'2d'});
    assert(N >= 2,'A rollout needs at least two states.');
    validateattributes(U,{'numeric'},{'vector','real','finite','numel',N-1});
    validateattributes(obj.l,{'numeric'},{'scalar','real','positive','finite'});
    validateattributes(dt,{'numeric'},{'scalar','real','positive','finite'});
    validateattributes(options.fps,{'numeric'},{'scalar','real','positive','finite'});
    validateattributes(options.speed,{'numeric'},{'scalar','real','positive','finite'});
    if ~isempty(options.Z)
        validateattributes(options.Z,{'numeric'},{'real','finite','size',[4 N]});
    end
    U = reshape(U,1,[]);
    bias = force_samples(options.disturbance,N-1);
    kick = force_samples(options.processKick,N-1);
    applied = U + bias + kick;
    t = (0:N-1)*dt;
    T = t(end);
    saveVideo = strlength(options.filename)>0;
    if ~isempty(options.time)
        validateattributes(options.time,{'numeric'},{'scalar','real','>=',0,'<=',T});
        assert(~saveVideo,'For a still, supply options.time without a video filename.');
        frameTimes = options.time;
    else
        % The final frame shows X(:,N). The encoded duration is within
        % half a frame of T/speed, except for very short clips (two frames).
        frameTimes = linspace(0,T,max(2,round(T*options.fps/options.speed)));
    end

    % Smooth only the drawn pose. Controls, noise and measurements retain
    % the actual sample-and-hold timing. X(2,:) is a continuous angle.
    pose = interp1(t,X(1:2,:)',frameTimes,'pchip')';
    trailTime = linspace(0,T,max(2,ceil(T*60)+1));
    trailPose = interp1(t,X(1:2,:)',trailTime,'pchip')';
    tip = [trailPose(1,:)+obj.l*sin(trailPose(2,:)); -obj.l*cos(trailPose(2,:))];
    margin = max(1.65,obj.l+0.25);
    xRange = [min([0 X(1,:)])-margin, max([0 X(1,:)])+margin];
    fig = figure('Name','Cart-pole replay','NumberTitle','off', ...
        'MenuBar','none','ToolBar','none','Visible',options.visible, ...
        'Position',[70 80 1280 720],'Resize','off');
    scene = cartpole_scene(fig,[0.033 0.206 0.58 0.60],obj.l,xRange,max([0.1 abs(applied)]));
    c = scene.color;
    display = make_dashboard(fig,c,t,X,applied,kick,options,obj.l);

    if saveVideo
        writer = VideoWriter(char(options.filename),'MPEG-4');
        writer.FrameRate = options.fps;
        writer.Quality = 97;
        open(writer);
        writerGuard = onCleanup(@() close(writer));
    end
    frame = [];
    clockStart = tic;
    for i = 1:numel(frameTimes)
        if ~isgraphics(fig), break; end  % closing the window ends playback
        nowTime = frameTimes(i);
        k = min(N,1+floor(nowTime/dt+1e-10));
        j = min(k,N-1);                 % final state has no new command
        z = [];
        if ~isempty(options.Z), z = options.Z(:,k); end
        history = tip(:,trailTime>nowTime-1.15 & trailTime<=nowTime);
        scene.update(pose(:,i),applied(j),z,history);
        display.update(nowTime,k,pose(:,i),[U(j) bias(j) kick(j) applied(j)]);
        if saveVideo || (nargout>1 && i==numel(frameTimes))
            captured = getframe(fig);  % even for an off-screen figure
            % High DPI displays may scale the window to an odd pixel count.
            frame = captured.cdata(1:2*floor(end/2),1:2*floor(end/2),:);
            if saveVideo, writeVideo(writer,frame); end
        elseif strcmpi(options.visible,'on')
            drawnow limitrate
            if isempty(options.time)
                pause(max(0,nowTime/options.speed-toc(clockStart)));
            end
        end
    end
    if nargout==0 && strcmpi(options.visible,'off') && isgraphics(fig)
        delete(fig);
    end
end

function values = force_samples(values,n)
    validateattributes(values,{'numeric'},{'vector','real','finite'});
    if isscalar(values), values = repmat(values,1,n); end
    assert(numel(values)==n,'Provide one force value per command, or a constant.');
    values = reshape(values,1,[]);
end

function dashboard = make_dashboard(fig,c,t,X,applied,kick,options,l)
% Coordinates in the page are normalized. Each graph has its own physical
% units and fixed limits, so its scale never changes during the replay.
    page = axes('Parent',fig,'Position',[0 0 1 1],'Visible','off', ...
        'XLim',[0 1],'YLim',[0 1],'Color','none');
    disableDefaultInteractivity(page);
    page.Toolbar = [];
    hold(page,'on');
    label(page,0.035,0.931,options.title,24,c.white,'left','bold');
    details = sprintf('Pole length  %.2f m       Sample period  %g ms',l,1000*t(2));
    label(page,0.036,0.870,details,13,c.muted);
    clockText = label(page,0.963,0.929,'',19,c.white,'right');
    label(page,0.963,0.870,sprintf('Playback   %gx',options.speed),12,c.muted,'right');
    line(page,[0.035 0.963],[0.823 0.823],'Color',c.grid,'LineWidth',2);
    progress = line(page,[0.035 0.035],[0.823 0.823],'Color',c.cyan,'LineWidth',2);
    line(page,[0.639 0.639],[0.060 0.778],'Color',c.grid,'LineWidth',1);
    line(page,[0.035 0.610],[0.164 0.164],'Color',c.grid,'LineWidth',1);

    % Read the force balance left to right. The gold arrow is the sum.
    names = {'Command','Disturbance','Actuator noise','Applied force'};
    colors = [c.white; c.muted; c.rose; c.gold];
    forceText = gobjects(1,4);
    for a = 1:4
        x0 = 0.036+0.148*(a-1);
        label(page,x0,0.121,names{a},12,c.muted);
        forceText(a) = label(page,x0,0.067,'',15,colors(a,:),'left','bold');
    end
    T = t(end);
    hasZ = ~isempty(options.Z);
    % The angle error is the smaller angle to the upright, for either
    % direction of swing. The measurement error is signed, in degrees.
    tilt = @(theta) abs(atan2d(sin(theta-pi),cos(theta-pi)));
    plots(1) = make_trace(page,0.764,'Angle to upright','deg',t,tilt(X(2,:)),[0 180],c.cyan,c,false);
    plots(2) = make_trace(page,0.575,'Applied force','N',t,applied,[],c.gold,c,true);
    plots(3) = make_trace(page,0.386,'Actuator noise','N',t,kick,[],c.rose,c,true);
    if hasZ
        line(page,[0.350 0.390],[0.870 0.870],'Color',c.violet, ...
            'LineWidth',1.5,'LineStyle','--','Marker','o','MarkerSize',7);
        label(page,0.401,0.870,'Sensor pose',13,c.violet);
        delta = options.Z(2,:)-X(2,:);
        signal = atan2d(sin(delta),cos(delta));
        plots(4) = make_trace(page,0.197,'Sensor angle error','deg',t,signal,[],c.violet,c,true);
    else
        signal = X(1,:);
        plots(4) = make_trace(page,0.197,'Cart position','m',t,signal,[],c.white,c,false);
    end
    for s = 0:4
        label(page,0.712+0.251*s/4,0.031,sprintf('%g s',T*s/4),10,c.muted,'center');
    end
    dashboard.update = @update;
    function update(seconds,k,pose,forces)
        clockText.String = sprintf('%05.2f  /  %05.2f s',seconds,T);
        progress.XData = [0.035 0.035+(0.963-0.035)*seconds/T];
        for b = 1:4
            forceText(b).String = sprintf('%+.2f N',forces(b));
        end
        if hasZ, last = signal(k); else, last = pose(1); end
        values = [tilt(pose(2)) forces(4) forces(3) last];
        for b = 1:4
            q = plots(b);
            if b==1
                q.val.String = sprintf('%.2f %s',values(b),q.unit);
            else
                q.val.String = sprintf('%+.2f %s',values(b),q.unit);
            end
            % The staircase uses two vertices at a control discontinuity.
            stop = min(numel(q.t),1+(1+q.held)*(k-1));
            set(q.trace,'XData',[q.t(1:stop) seconds],'YData',[q.y(1:stop) values(b)]);
            set(q.point,'XData',seconds,'YData',values(b));
        end
    end
end

function q = make_trace(page,y0,name,unit,t,y,range,color,c,held)
    if isempty(range)
        peak = max(abs(y));
        if peak<1e-9, peak = 1; end
        % Round the axis out to two significant digits.
        step = 10^(floor(log10(peak))-1);
        range = [-1 1]*ceil(peak/step)*step;
    end
    label(page,0.672,y0,name,13,c.white,'left','bold');
    q.val = label(page,0.963,y0,'',13,color,'right','bold');
    q.unit = unit;
    q.held = held;
    x0 = 0.712; width = 0.251; height = 0.098;
    bottom = y0-0.125;
    ax = axes('Parent',page.Parent,'Position',[x0 bottom width height], ...
        'XLim',[0 t(end)],'YLim',range,'Color','none','Visible','off');
    disableDefaultInteractivity(ax);
    ax.Toolbar = [];
    hold(ax,'on');
    for s = 0:4
        line(ax,[1 1]*t(end)*s/4,range,'Color',c.grid);
    end
    for j = 1:2
        line(ax,[0 t(end)],[1 1]*range(j),'Color',c.grid);
        label(page,x0-0.011,bottom+(j-1)*height,sprintf('%g',range(j)),10,c.muted,'right');
    end
    line(ax,[0 t(end)],[0 0],'Color',c.muted*0.61);
    stroke = 1.4;
    if held && numel(t)>200, stroke = 0.80; end
    q.trace = line(ax,NaN,NaN,'Color',color,'LineWidth',stroke);
    q.point = line(ax,NaN,NaN,'Color',color,'Marker','o','MarkerSize',6, ...
        'MarkerFaceColor',color,'Clipping','off');
    if held
        if numel(y)<numel(t), y(end+1) = y(end); end
        [q.t,q.y] = stairs(t,y);
        q.t = reshape(q.t,1,[]); q.y = reshape(q.y,1,[]);
    else
        q.t = t; q.y = y;
    end
end

function h = label(ax,x,y,str,sz,color,align,weight)
    if nargin<7, align = 'left'; end
    if nargin<8, weight = 'normal'; end
    h = text(ax,x,y,str,'Color',color,'FontName','Segoe UI', ...
        'FontSize',sz,'FontWeight',weight,'HorizontalAlignment',align, ...
        'VerticalAlignment','middle','Interpreter','none');
end
