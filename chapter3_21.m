function [r,fig] = chapter3_21(visible)
    % CHAPTER3_21   Which map residuals belong to another car?
    % r = chapter3_21(false); disp(r.summary); disp(r.trials(6).speed)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    road = lab.racing.traffic_road();
    names = ["empty" "jump" "bias" "parked" "slow" "dropout"];
    r.lesson = 21;
    rows = cell(numel(names),1);
    for j = 1:numel(names)
        [r.trials(j),rows{j}] = trial(road,names(j));
    end
    r.summary = vertcat(rows{:});
    if nargout==0, disp(r.summary); end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    fig = draw(r,road.grid,visible);
end

function [a,row] = trial(road,name)
    p = lab.racing.sim1_parameters();
    dt = p.Ts;
    t = (0:50)'*dt;
    n = numel(t);
    present = ismember(name,["parked" "slow" "dropout"]);
    if present
        ego = lab.racing.traffic_pose(road,-13+.9*t);
        v = .24*(name~="parked");
        front = lab.racing.traffic_pose(road,-10+v*t);
        % Bounded positioning error, common to both methods. All lengths in m.
        estimate = ego+[.009*sin(23*t) .009*cos(19*t) deg2rad(.12)*sin(15*t)];
    else
        ego = lab.racing.traffic_pose(road,32+1.25*t);
        d = .08*((name=="bias") | ((name=="jump") & ((1:n)'==15 | (1:n)'==16)));
        estimate = ego+d.*[-sin(ego(:,3)) cos(ego(:,3)) zeros(n,1)];
    end
    a.name = name;
    a.t = t;
    a.estimate = estimate;
    a.one = nan(n,2);
    a.filtered = nan(n,4);
    a.age = nan(n,1);
    a.count = zeros(n,1);
    a.sigma = nan(n,1);
    track = [];
    leader = [];
    for k = 1:n
        if present, leader = front(k,:); end
        scan = lab.racing.traffic_scan(road,ego(k,:),leader);
        if name=="dropout" && k>=26 && k<=30, scan.range(:) = NaN; end
        [track,obs] = lab.racing.traffic_track(road,estimate(k,:),scan,track,dt);
        if k==15, a.snapshot = obs; end
        a.count(k) = size(obs.centres,1);
        if a.count(k)>0, a.one(k,:) = obs.centres(1,:); end
        if track.valid
            a.filtered(k,:) = track.x';
            a.age(k) = track.age;
            a.sigma(k) = sqrt(trace(track.P(1:2,1:2)));
        end
    end
    % Truth only enters scoring. Count a wrong location as both FP and FN.
    a.truth = nan(n,2);
    a.speed = nan(n,3);
    a.speed(:,1) = [NaN;vecnorm(diff(a.one),2,2)/dt];
    a.speed(:,2) = vecnorm(a.filtered(:,3:4),2,2);
    if present
        a.truth = front(:,1:2)+p.lr*[cos(front(:,3)) sin(front(:,3))];
        a.speed(:,3) = [NaN;vecnorm(diff(a.truth),2,2)/dt];
    end
    errorM = [vecnorm(a.one-a.truth,2,2) vecnorm(a.filtered(:,1:2)-a.truth,2,2)];
    correct = errorM<=.15;
    reports = [isfinite(a.one(:,1)) isfinite(a.filtered(:,1))];
    fp = sum(reports & ~correct);
    fn = sum(present & ~correct);
    % Compare speed only on common outputs after 0.4 s, retaining misses above.
    keep = t>=.4 & all(isfinite(a.speed),2);
    rms = sqrt(mean((a.speed(keep,1:2)-a.speed(keep,3)).^2,1));
    row = table(name,fp(1),fp(2),fn(1),fn(2),nnz(keep),rms(1),rms(2),...
        'VariableNames',{'scene','fpOne','fpKF','missOne','missKF','speedN','rmsOne','rmsKF'});
end

function fig = draw(r,grid,visible)
    [fig,ax,c] = lesson_figure(visible,"3.21   A new lidar return is a hypothesis",...
        ["A   Empty bend, 8 cm pose error" "B   A brief localization jump" "C   Persistent bias" ...
         "D   Missed detections" "E   Slow car, differentiated positions" "F   Five missing scans"]);
    a = r.trials(2);
    obs = a.snapshot;
    imagesc(ax(1),grid.x,grid.y,double(~grid.free))
    colormap(ax(1),[1 1 1;.82 .86 .90])
    axis(ax(1),'xy','equal')
    xlim(ax(1),[-3 2.5]), ylim(ax(1),[1.2 6.7])
    plot(ax(1),obs.residual(:,1),obs.residual(:,2),'.','Color',c(1,:))
    plot(ax(1),obs.centres(:,1),obs.centres(:,2),'o','Color',c(3,:),'LineWidth',1.4)
    plot(ax(1),a.estimate(15,1),a.estimate(15,2),'^','MarkerFaceColor',c(2,:),'Color',c(2,:))
    xlabel(ax(1),'x (m)'), ylabel(ax(1),'y (m)')
    for j = 2:3
        a = r.trials(j);
        stairs(ax(j),a.t,a.count,'Color',c(1,:),'LineWidth',1.4)
        stairs(ax(j),a.t,isfinite(a.age),'Color',c(2,:),'LineWidth',2)
        xlabel(ax(j),'Time (s)'), ylabel(ax(j),'Count per scan')
        ylim(ax(j),[-.3 max(a.count)+.5])
        legend(ax(j),["Candidates" "Confirmed"],'Location','southoutside','Box','off','Orientation','horizontal')
    end
    h = bar(ax(4),r.summary{4:6,4:5});
    for j = 1:2, h(j).FaceColor = c(j,:); end
    set(ax(4),'XTick',1:3,'XTickLabel',["Parked" "Slow" "Dropout"])
    ylim(ax(4),[0 6])
    ylabel(ax(4),'Missed frames (of 51)')
    legend(ax(4),["Single" "Tracked"],'Location','northwest','Box','off')
    a = r.trials(5);
    plot(ax(5),a.t,a.speed(:,1:2),'LineWidth',1.5)
    plot(ax(5),a.t,a.speed(:,3),'--','Color',c(3,:),'LineWidth',1.5)
    xlabel(ax(5),'Time (s)'), ylabel(ax(5),'Speed (m/s)')
    legend(ax(5),["Difference" "Tracked" "Truth"],'Location','southoutside','Orientation','horizontal','Box','off')
    a = r.trials(6);
    y = 100*vecnorm(a.filtered(:,1:2)-a.truth,2,2);
    plot(ax(6),a.t,y,'Color',c(2,:),'LineWidth',1.6)
    plot(ax(6),a.t,100*a.sigma,'--','Color',c(3,:),'LineWidth',1.5)
    k = a.age>0;
    plot(ax(6),a.t(k),y(k),'o','Color',c(1,:),'MarkerFaceColor',c(1,:))
    xlabel(ax(6),'Time (s)'), ylabel(ax(6),'Position (cm)')
    legend(ax(6),["Error" "RMS spread" "Coasting"],'Location','southoutside','Orientation','horizontal','Box','off')
end
