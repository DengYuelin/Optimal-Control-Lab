function fig = replay(r,options)
    % REPLAY   Play a recorded 1.13-1.15 rollout or inspect one sample.
    % lab.quad.replay(r,struct('speed',0.5))
    % f = lab.quad.replay(r,struct('time',1.2,'visible','off'));
    if nargin<2, options = struct(); end
    if ~isfield(options,'visible'), options.visible = get(groot,'DefaultFigureVisible'); end
    if ~isfield(options,'speed'), options.speed = 1; end
    validateattributes(options.speed,{'double'},{'scalar','positive','finite'})
    clip = r.replay;
    t = clip.t;
    X = clip.X;
    m = r.model;
    p = X(1:3,:);
    if isfield(options,'time')
        validateattributes(options.time,{'double'},{'scalar','finite','>=',t(1),'<=',t(end)})
        [~,frames] = min(abs(t-options.time));
    else
        stride = max(1,round(1/(30*(t(2)-t(1)))));
        frames = unique([1:stride:numel(t) numel(t)]);
    end
    navy = [0.09 0.20 0.30]; teal = [0 0.44 0.41]; red = [0.76 0.27 0.12];
    fig = figure('Name',clip.label,'Visible',options.visible,'NumberTitle','off',...
        'Color','w','Position',[90 90 1020 510]);
    gridLayout = tiledlayout(fig,2,3,'TileSpacing','compact','Padding','compact');
    title(gridLayout,clip.label,'Color',navy,'FontSize',16)
    ax = nexttile(gridLayout,[2 2]);
    hold(ax,'on')
    points = p;
    if ~isempty(clip.target)
        a = clip.target(1:3,:);
        plot3(ax,a(1,:),a(2,:),a(3,:),'--','Color',red,'LineWidth',1.4)
        points = [points a];
    end
    trail = plot3(ax,NaN,NaN,NaN,'Color',teal,'LineWidth',2);
    if ~isempty(clip.target)
        legend(ax,[clip.comparison "Executed"],'Location','southoutside',...
            'Orientation','horizontal','Box','off','AutoUpdate','off')
    end
    grid(ax,'on'), axis(ax,'equal'), view(ax,[-33 24])
    lo = min(points,[],2)-0.36; hi = max(points,[],2)+0.36;
    xlim(ax,[lo(1) hi(1)]), ylim(ax,[lo(2) hi(2)]), zlim(ax,[lo(3) hi(3)])
    xlabel(ax,'World x (m)'), ylabel(ax,'World y (m)'), zlabel(ax,'World z (m)')
    arms = plot3(ax,NaN,NaN,NaN,'Color',navy,'LineWidth',2);
    motors = plot3(ax,NaN,NaN,NaN,'o','Color',navy,'MarkerSize',7,'MarkerFaceColor','w');
    nose = plot3(ax,NaN,NaN,NaN,'o','Color',red,'MarkerSize',8,'MarkerFaceColor',red);
    normal = plot3(ax,NaN,NaN,NaN,'Color',teal,'LineWidth',2);
    clock = title(ax,'','Color',navy);
    top = nexttile(gridLayout);
    bars = bar(top,1:4,clip.U(:,1),'FaceColor',teal);
    set(top,'Box','off','YGrid','on','XTick',1:4,'XTickLabel',["Front" "Left" "Rear" "Right"])
    ylim(top,[0 m.fmax+0.4])
    yline(top,m.fmax,':','Color',red)
    ylabel(top,'Thrust (N)')
    title(top,'Applied rotor forces','Color',navy)
    side = nexttile(gridLayout);
    b = lab.quad.up(X(4:7,:));
    if isfield(clip,'yaw')
        angle = rad2deg(clip.yaw);
        quantity = 'Heading from world x';
    else
        angle = rad2deg(atan2(vecnorm(b(1:2,:)),b(3,:)));
        quantity = 'Tilt from vertical';
    end
    plot(side,t,angle,'Color',teal,'LineWidth',1.7)
    set(side,'Box','off','YGrid','on')
    xlim(side,t([1 end]))
    ylim(side,[min(angle)-1 max(5,1.15*max(angle))])
    cursor = xline(side,t(1),'Color',navy,'LineWidth',1.5);
    title(side,quantity,'Color',navy)
    xlabel(side,'Time (s)'), ylabel(side,'Angle (deg)')
    begin = tic;
    for i = frames
        if ~isgraphics(fig), break; end
        q = X(4:7,i);
        rotor = m.arm*[1 0 -1 0;0 1 0 -1;0 0 0 0];
        rq = lab.quad.product(lab.quad.product(q,[zeros(1,4);rotor]),q.*[1;-1;-1;-1]);
        actual = p(:,i)+rq(2:4,:);
        update(arms,[actual(:,[1 3]) NaN(3,1) actual(:,[2 4])])
        update(motors,actual)
        update(nose,actual(:,1))
        update(normal,[p(:,i) p(:,i)+1.4*m.arm*b(:,i)])
        update(trail,p(:,1:i))
        bars.YData = clip.U(:,min(i,end));
        cursor.Value = t(i);
        clock.String = sprintf('%.2f s    |    z = %.3f m    |    front rotor in orange',t(i),p(3,i));
        if strcmpi(options.visible,'on')
            drawnow limitrate
            if numel(frames)>1, pause(max(0,t(i)/options.speed-toc(begin))); end
        end
    end
end

function update(obj,xyz)
    set(obj,'XData',xyz(1,:),'YData',xyz(2,:),'ZData',xyz(3,:))
end
