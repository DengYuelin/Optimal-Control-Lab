function fig = replay(r,ids,options)
    % REPLAY   Compare two outer-loop flights. A dot marks the mass centre.
    % lab.flight.replay(chapter1_21(),[4 6])
    % lab.flight.replay(chapter1_22(),[5 6],struct('time',2.3))
    if nargin<3, options = struct(); end
    if ~isfield(options,'visible'), options.visible = 'on'; end
    validateattributes(ids,{'numeric'},{'vector','numel',2,'integer','>=',1,'<=',numel(r.runs)})
    flights = r.runs(ids);
    col = [0.76 0.27 0.12;0 0.44 0.41];
    dt = r.settings.dt;
    last = max([flights.duration]);
    times = 0:dt:last;
    if isfield(options,'time')
        validateattributes(options.time,{'double'},{'finite','scalar','>=',0,'<=',last})
        times = dt*round(options.time/dt);
    end
    fig = figure('Name','Flight | two recorded outer-loop runs','Color','w',...
        'Visible',options.visible,'Position',[60 90 1040 500]);
    layout = tiledlayout(fig,1,2,'Padding','compact','TileSpacing','compact');
    ax = nexttile(layout);
    hold(ax,'on'), grid(ax,'on'), view(ax,-20,37)
    p = lab.flight.path(linspace(0,1,301));
    plot3(ax,p(1,:),p(2,:),p(3,:),':','Color',[.12 .21 .34],'LineWidth',1.4)
    xlabel(ax,'World x (m)'), ylabel(ax,'World y (m)'), zlabel(ax,'Height (m)')
    axis(ax,[-.5 6.5 -1.8 1.8 .6 2.6]), daspect(ax,[1 1 1])
    title(ax,'Measured position')
    b = nexttile(layout);
    hold(b,'on'), grid(b,'on')
    xlim(b,[0 last])
    ylim(b,[0 max([flights.peak r.settings.radius])*1.2])
    yline(b,r.settings.radius,':','Radius','LineWidth',1.4)
    xlabel(b,'Time (s)'), ylabel(b,'Distance to curve (m)')
    title(b,'Tube check at sample instants')
    tail = gobjects(1,2); head = tail; errors = tail;
    for j = 1:2
        tail(j) = plot3(ax,NaN,NaN,NaN,'Color',col(j,:),'LineWidth',2);
        head(j) = plot3(ax,NaN,NaN,NaN,'o','MarkerSize',8,'MarkerFaceColor',col(j,:),'Color',col(j,:));
        errors(j) = plot(b,NaN,NaN,'Color',col(j,:),'LineWidth',1.8);
    end
    if ismember('objective',r.summary.Properties.VariableNames)
        names = r.summary.objective(ids);
    else
        names = r.summary.terminal(ids)+", GP="+string(r.summary.useGP(ids));
    end
    legend(ax,tail,names,'Box','off','Location','southoutside')
    started = tic;
    for t = times
        if ~isgraphics(fig), return; end
        for j = 1:2
            a = flights(j);
            k = min(numel(a.t),1+round(t/dt));
            p = a.X(1:3,1:k);
            set(tail(j),'XData',p(1,:),'YData',p(2,:),'ZData',p(3,:))
            set(head(j),'XData',p(1,end),'YData',p(2,end),'ZData',p(3,end))
            set(errors(j),'XData',a.t(1:k),'YData',a.distance(1:k))
        end
        title(layout,sprintf('Flight time   %.1f s',t),'FontSize',15)
        if strcmpi(options.visible,'on')
            drawnow
            if numel(times)>1, pause(max(0,t+dt-toc(started))); end
        end
    end
end
