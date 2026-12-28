function [r,fig] = chapter3_05(visible,folder)
    % CHAPTER3_05   Which speed and yaw calibration errors can the car observe?
    % r = chapter3_05(false); disp(r.summary); disp(r.probes)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = ''; end
    [packet,ref] = lab.racing.fusion_tape(folder);
    r.lesson = 5;
    r.packet = packet;
    r.ref = ref;
    r.t = packet.t;
    bare = packet;
    bare.fix = bare.fix([],:);
    r.odom = lab.racing.fusion_ekf(bare);
    r.fixed = lab.racing.fusion_ekf(packet,"aligned",Inf,false);
    r.joint = lab.racing.fusion_ekf(packet);
    names = ["odom" "fixed" "joint"];
    rows = cell(3,1);
    for i = 1:3
        [rows{i},r.err.(names(i))] = lab.racing.fusion_score(names(i),r.(names(i)),ref);
    end
    r.summary = vertcat(rows{:});
    [r.probes,r.trials] = excitation(ref.cal);
    if nargout==0, disp(r.summary); disp(r.probes); end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    fig = draw(r,visible);
end

function [summary,trials] = excitation(cal)
    % Three controlled drives with identical noise and a matched kinematic model.
    % Keep this observability check independent of tire slip on the incident lap.
    dt = .01;
    n = 600;
    p.t = (0:n)'*dt;
    p.sigma = [.02 .02 .01];
    stamp = (11:10:n+1)';
    stream = RandStream('mt19937ar','Seed',350);
    noise = randn(stream,numel(stamp),3).*p.sigma;
    gyroNoise = .003*randn(stream,n,1);
    rates = [zeros(n,1) ones(n,1) [ones(n/2,1);-ones(n/2,1)]];
    speed = 2.4;
    p.speed = speed*(1+cal(1))*ones(n,1);
    names = ["straight";"constant";"reverse"];
    rows = cell(3,1);
    for i = 1:3
        yaw = [0;cumsum(dt*rates(:,i))];
        mid = (yaw(1:end-1)+yaw(2:end))/2;
        xy = [0 0;cumsum(dt*speed*[cos(mid) sin(mid)],1)];
        pose = [xy(stamp,:) yaw(stamp)]+noise;
        pose(:,3) = mod(pose(:,3)+pi,2*pi)-pi;
        p.gyro = (1+cal(3))*rates(:,i)+cal(2)+gyroNoise;
        p.fix = table(stamp,stamp,pose,'VariableNames',{'stamp','arrival','pose'});
        out = lab.racing.fusion_ekf(p);
        trials.(names(i)) = out;
        % Rank only the angular bias/scale subproblem, not the whole EKF.
        angularRank = rank([ones(n,1) rates(:,i)]);
        rows{i} = table(names(i),angularRank,100*out.x(end,4),out.x(end,5),100*out.x(end,6),...
            out.sigma(end,5),100*out.sigma(end,6),'VariableNames',...
            {'drive','angularRank','speedPct','biasRadS','gyroPct','biasStdRadS','gyroStdPct'});
    end
    summary = vertcat(rows{:});
end

function fig = draw(r,visible)
    [fig,ax,c] = lesson_figure(visible,"3.5   Can the car distinguish gyro bias from scale error?",...
        ["A   Same incident, different inputs" "B   Pose fixes every 100 ms" ...
         "C   Heading innovation" "D   Gyro bias estimate" ...
         "E   Gyro scale error estimate" "F   What the maneuvers reveal"]);
    plot(ax(1),r.ref.pose(:,1),r.ref.pose(:,2),'Color',c(3,:),'LineWidth',2.6)
    plot(ax(1),r.odom.x(:,1),r.odom.x(:,2),'Color',c(1,:),'LineWidth',1.3)
    plot(ax(1),r.joint.x(:,1),r.joint.x(:,2),'--','Color',c(2,:),'LineWidth',1.3)
    axis(ax(1),'equal'), axis(ax(1),'padded')
    xlabel(ax(1),'Start frame x (m)'), ylabel(ax(1),'Start frame y (m)')
    legend(ax(1),["Truth" "Odom." "Joint"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')
    for i = 1:2
        names = ["fixed" "joint"];
        id = names(i);
        plot(ax(2),r.t,rad2deg(r.err.(id).yaw),'Color',c(i,:),'LineWidth',1)
        plot(ax(3),r.t(r.packet.fix.stamp),rad2deg(r.(id).innovation(:,3)),...
            '.-','Color',c(i,:),'LineWidth',.8,'MarkerSize',6)
    end
    ylabel(ax(2),'Heading error (deg)'), ylabel(ax(3),'Measured minus predicted (deg)')
    for j = 2:3
        legend(ax(j),["Fixed calibration" "Joint EKF"],'Location','southoutside',...
            'Orientation','horizontal','Box','off')
    end
    scale = [1 100];
    for i = 1:2
        a = ax(3+i);
        y = scale(i)*r.joint.x(:,4+i);
        s = 2*scale(i)*r.joint.sigma(:,4+i);
        fill(a,[r.t;flipud(r.t)],[y-s;flipud(y+s)],c(2,:),...
            'FaceAlpha',.16,'EdgeColor','none')
        plot(a,r.t,y,'Color',c(2,:),'LineWidth',1.5)
        yline(a,scale(i)*r.ref.cal(i+1),'--','Color',c(1,:),'LineWidth',1.7)
        legend(a,["2 std" "Estimate" "Injected"],'Location','southoutside',...
            'Orientation','horizontal','Box','off')
    end
    ylabel(ax(4),'Bias (rad/s)'), ylabel(ax(5),'Scale error (%)')
    for i = 1:3
        s = r.trials.(r.probes.drive(i)).sigma;
        plot(ax(6),(0:size(s,1)-1)*.01,100*s(:,6),'Color',c(i,:),'LineWidth',1.7)
    end
    ylabel(ax(6),'Gyro scale std (percentage points)')
    legend(ax(6),["Straight" "Constant turn" "Turn reversal"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')
    for j = 2:6, xlabel(ax(j),'Time (s)'); end
end
