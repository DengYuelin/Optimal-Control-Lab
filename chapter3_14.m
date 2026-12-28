function [r,fig] = chapter3_14(visible,folder,through)
    % CHAPTER3_14   Hold local steering continuous when a loop changes the map frame.
    % r = chapter3_14(false); disp(r.summary)
    % early = chapter3_14(false,'',46.96); % not enough loop evidence yet
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = ''; end
    if nargin<3, through = Inf; end
    validateattributes(through,{'double'},{'scalar','real','>=',1})
    [z,scan] = lab.racing.explore_log(folder);
    p = lab.racing.sim1_parameters();
    last = find(scan.t<=through+1e-9,1,'last');
    scan.t = scan.t(1:last);
    scan.range = scan.range(1:last,:);
    z = z(1:4*(last-1)+1,:);
    z.deltaApplied(end) = NaN;
    a = lab.racing.slam_frontend(z,scan);
    g = lab.racing.loop_graph(a,scan);
    k = g.frame;
    j = 4*(k-1)+1;
    r.lesson = 14;
    r.t = scan.t(k);
    r.verified = g.verified;
    r.evidence = g.evidence;
    r.mode = "explore";
    if r.verified, r.mode = "mapAligned"; end
    r.before = g.before(end,:);
    r.after = g.after(end,:);
    r.change = r.after-r.before;
    % The driver never needs world pose. This is the local action available
    % even if a return cannot be verified or the map is not yet usable.
    r.local = lab.racing.explore_step(scan.range(k,:)',z.omegaRear(j)*p.wheelRadius,z.deltaApplied(j-1));
    wheel = 0;
    for i = 1:j-1
        wheel = lab.racing.steer_step(wheel,z.deltaApplied(i),p,"servo");
    end
    r.trial = lab.racing.handoff_trial(g.before(end-1,:),r.before,r.after,...
        z.omegaRear(j-4)*p.wheelRadius,wheel,z.deltaApplied(j-1));
    r.summary = r.trial.summary;
    r.referenceError = max(abs(r.trial.cmd(:,1)-r.trial.cmd(:,3)));
    if nargout==0, disp(r.mode); disp(r.change); disp(r.summary); end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    fig = draw(r,visible);
end

function fig = draw(r,visible)
    [fig,ax,c] = lesson_figure(visible,"3.14   One physical car, two coordinate frames",...
        ["A   Reference at the handoff" "B   What feedback sees" ...
         "C   Steering target at 25 Hz" "D   Lateral motion in one frame"]);
    h = r.trial;
    plot(ax(1),h.reference(:,1),h.reference(:,2),'Color',c(3,:),'LineWidth',2)
    plot(ax(1),h.mapReference(:,1),h.mapReference(:,2),'--','Color',c(2,:),'LineWidth',2)
    plot(ax(1),r.before(1),r.before(2),'o','MarkerFaceColor',c(3,:),'Color',c(3,:),'HandleVisibility','off')
    plot(ax(1),r.after(1),r.after(2),'o','MarkerFaceColor',c(2,:),'Color',c(2,:),'HandleVisibility','off')
    plot(ax(1),[r.before(1) r.after(1)],[r.before(2) r.after(2)],':','Color',c(1,:),...
        'LineWidth',1.4,'HandleVisibility','off')
    axis(ax(1),'equal'), axis(ax(1),'padded')
    xlabel(ax(1),'x (m)'), ylabel(ax(1),'y (m)')
    legend(ax(1),["Continuous frame" "Corrected map"],'Location','southoutside','Orientation','horizontal','Box','off')
    colors = c([3 1 2],:);
    b = bar(ax(2),h.summary.inputCm,.63,'FaceColor','flat');
    b.CData = colors;
    span = max(1,max(abs(h.summary.inputCm)));
    ylim(ax(2),[min(0,min(h.summary.inputCm))-.18*span max(0,max(h.summary.inputCm))+.18*span])
    for m = 1:3
        y = h.summary.inputCm(m);
        text(ax(2),m,y+sign(y+eps)*.08*span,sprintf('%+.2f',y),'HorizontalAlignment','center')
    end
    set(ax(2),'XTick',1:3,'XTickLabel',["Continuous" "Pose only" "Both"])
    ylabel(ax(2),'Initial lateral error (cm)')
    styles = ["-" "-" "--"];
    for i = 1:3
        stairs(ax(3),[-.04;h.t(h.tick);h.t(end)],rad2deg([h.target;h.cmd(:,i);h.cmd(end,i)]),...
            styles(i),'LineWidth',2.2-.3*i,'Color',colors(i,:))
        plot(ax(4),h.t,100*h.ey(:,i),styles(i),'LineWidth',2.2-.3*i,'Color',colors(i,:))
    end
    for i = 3:4
        xlabel(ax(i),'Time since handoff (s)')
        legend(ax(i),["Continuous" "Pose only" "Both"],'Location','southoutside',...
            'Orientation','horizontal','Box','off')
    end
    ylabel(ax(3),'Wheel target (deg)'), ylabel(ax(4),'Physical lateral error (cm)')
end
