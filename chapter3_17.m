function [r,fig] = chapter3_17(visible,geom)
    % CHAPTER3_17   Trace a corner speed bound backwards along a closed lap.
    % r = chapter3_17(false); disp(r.summary); disp(r.braking)
    % Optional geom has the lap_plan format [x y left right], in metres.
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2
        road = lab.racing.learned_track();
        geom = road.geom;
    end
    r.lesson = 17;
    r.cap = 3.4;
    r.use = .76;
    [plan,r.xy] = lab.racing.lap_plan(geom,.75,r.cap,r.use);
    r.kappa = plan(:,3);
    r.ds = vecnorm(circshift(r.xy,-1)-r.xy,2,2);
    r.s = [0;cumsum(r.ds(1:end-1))];
    r.length = sum(r.ds);
    r.normal = lab.racing.speed_envelope(r.ds,r.kappa,.75,r.cap,r.use);
    r.low = lab.racing.speed_envelope(r.ds,r.kappa,.44,r.cap,r.use);
    p = r.normal;
    q = r.low;
    assert(isequal(plan(:,2),p.v),'lab:Speed','Lap planner and speed pass disagree.')

    % Move the storage seam to the segment asking for the hardest braking.
    % Keep every physical sample, including the pointwise curvature.
    [~,i] = min((circshift(p.point,-1).^2-p.point.^2)./(2*r.ds));
    r.focus = i;
    n = numel(r.s);
    order = [i+1:n 1:i]';
    open = lab.racing.speed_envelope(r.ds(order(1:end-1)),r.kappa(order),.75,r.cap,r.use,false);
    wrap = lab.racing.speed_envelope(r.ds(order),r.kappa(order),.75,r.cap,r.use,true);
    r.open = zeros(n,1);
    r.open(order) = open.v;
    r.seamError = max(abs(wrap.v-p.v(order)));
    r.braking = [trigger(r,p,.75);trigger(r,q,.44)];

    % The last two columns are evaluated with the same reduced grip. Only
    % the final one recomputes the target speeds. Check every edge, N->1 too.
    method = ["point";"forward";"open";"cyclic";"oldOnLow";"replanned"];
    r.v = [p.point p.forward r.open p.v p.v q.v];
    mu = [.75 .75 .75 .75 .44 .44];
    drive = [repmat(p.drive,1,4) q.drive q.drive];
    brake = [repmat(p.brake,1,4) q.brake q.brake];
    next = circshift(r.v,-1,1);
    r.ax = (next.^2-r.v.^2)./(2*r.ds);
    r.ay = abs(r.kappa).*r.v.^2;
    r.demand = hypot(r.ax,r.ay)./(9.81*mu);
    epsA = 1e-9;
    timeS = sum(2*r.ds./(r.v+next),1);
    r.summary = table(method,mu',min(r.v)',timeS',max(r.ax)',-min(r.ax)',...
        sum(r.ax>drive+epsA)',sum(r.ax<-brake-epsA)',...
        sum(r.ay>9.81*r.use*mu+epsA)',max(r.demand)',...
        'VariableNames',{'method','mu','minSpeed','planS','maxDrive','maxBrake',...
        'driveOver','brakeOver','lateralOver','peakRatio'});
    if nargout==0, disp(r.summary); disp(r.braking); end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    fig = draw(r,visible);
end

function a = trigger(r,p,mu)
    % Which downstream point most limits entry speed by braking alone?
    % Traverse one full lap, starting on the selected approach segment.
    i = r.focus;
    seq = [i:numel(r.s) 1:i-1]';
    distance = [0;cumsum(r.ds(seq(1:end-1)))];
    [upper2,t] = min(p.point(seq).^2+2*p.brake*distance);
    index = seq(t);
    limit = p.point(index);
    target = r.s(i)+distance(t);
    brakeM = (r.cap^2-limit^2)/(2*p.brake);
    a = table(mu,p.brake,index,target,limit,brakeM,target-brakeM,sqrt(upper2),...
        'VariableNames',{'mu','brake','index','targetM','speed','brakeM','startM','entry'});
end

function fig = draw(r,visible)
    [fig,ax,c] = lesson_figure(visible,"3.17   How far ahead must we brake?",...
        ["A   Same line, different grip" "B   One corner, three speed tables" ...
         "C   Requested acceleration" "D   Move the storage seam" ...
         "E   Where braking starts" "F   Old plan on low grip"]);
    p = r.normal;
    q = r.low;
    x = r.s(r.focus);
    [s,idx] = sort(mod(r.s-x+r.length/2,r.length)-r.length/2+x);
    near = idx(s>=x-3 & s<x+6);
    t = s(s>=x-3 & s<x+6);
    plot(ax(1),[r.s;r.length],p.v([1:end 1]),'Color',c(3,:),'LineWidth',1.6)
    plot(ax(1),[r.s;r.length],q.v([1:end 1]),'Color',c(1,:),'LineWidth',1.5)
    xline(ax(1),x,':')
    xlim(ax(1),[0 r.length])
    legend(ax(1),["\mu = 0.75" "\mu = 0.44"],'Location','southoutside','Orientation','horizontal','Box','off')

    styles = [":" "--" "-"];
    cols = [1 2 4];
    for j = 1:3
        plot(ax(2),t,r.v(near,cols(j)),styles(j),'Color',c(j,:),'LineWidth',2)
        stairs(ax(3),t,r.ax(near,cols(j)),styles(j),'Color',c(j,:),'LineWidth',1.65)
    end
    ylim(ax(2),[min(r.v(near,4))-.06 r.cap+.05])
    yline(ax(3),[p.drive -p.brake],'k-','LineWidth',.8)
    for j = 2:3
        xlim(ax(j),[x-1 x+4])
        legend(ax(j),["Point" "Forward" "Cyclic"],'Location','southoutside','Orientation','horizontal','Box','off')
    end
    plot(ax(4),t,r.open(near),'o-','Color',c(1,:),'LineWidth',1.3,'MarkerSize',4)
    plot(ax(4),t,p.v(near),'.-','Color',c(3,:),'LineWidth',1.8,'MarkerSize',12)
    xline(ax(4),x+r.ds(r.focus)/2,':','Cut','LabelVerticalAlignment','bottom')
    xlim(ax(4),[x-.55 x+.65])
    ylim(ax(4),[min(r.v(near(abs(t-x)<.7),4))-.06 r.cap+.05])
    legend(ax(4),["Missing edge" "Cyclic"],'Location','southoutside','Orientation','horizontal','Box','off')

    plot(ax(5),t,p.v(near),'Color',c(3,:),'LineWidth',1.9)
    plot(ax(5),t,q.v(near),'Color',c(1,:),'LineWidth',1.9)
    colors = [3 1];
    for j = 1:2
        plot(ax(5),[r.braking.startM(j) r.braking.targetM(j)],[r.cap r.braking.speed(j)],...
            'o','Color',c(colors(j),:),'MarkerFaceColor','w','LineWidth',1.8)
    end
    xlim(ax(5),[x-2.5 x+1.6])
    legend(ax(5),["\mu = 0.75" "\mu = 0.44"],'Location','southoutside','Orientation','horizontal','Box','off')
    plot(ax(6),r.s,r.demand(:,5),'Color',c(1,:),'LineWidth',1.55)
    plot(ax(6),r.s,r.demand(:,6),'Color',c(2,:),'LineWidth',1.35)
    yline(ax(6),1,'k:')
    xlim(ax(6),[0 r.length])
    legend(ax(6),["Old" "Replanned"],'Location','southoutside','Orientation','horizontal','Box','off')
    for j = 1:6, xlabel(ax(j),'Distance along line (m)'), end
    for j = [1 2 4 5], ylabel(ax(j),'Target speed (m/s)'), end
    ylabel(ax(3),'Longitudinal (m/s^2)')
    ylabel(ax(6),'Acceleration / (\mu g)')
end
