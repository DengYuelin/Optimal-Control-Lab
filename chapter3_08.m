function [r,fig] = chapter3_08(visible,folder)
    % CHAPTER3_08   Point-to-line ICP with a moving or fixed target.
    % r = chapter3_08(false); disp(r.summary); disp(r.probe)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = ''; end
    [z,truth,scan] = lab.racing.lidar_log(folder);
    map = lab.racing.icp_map();
    step = lab.racing.icp_motion(z);
    % Declare one common initial pose. After this only onboard observations
    % and (for the last run) the static track map enter localization.
    initial = [truth.xR(1) truth.yR(1) truth.psi(1)];
    r = follow(scan,step,map,initial);
    r.lesson = 8;
    r.t = scan.t;

    % Independent trajectory scores and a separate single-scan diagnostic.
    r.reference = [truth.xR(1:4:end) truth.yR(1:4:end) unwrap(truth.psi(1:4:end))];
    method = ["odometry";"frame";"map"];
    for k = 1:numel(method)
        path = r.path.(method(k));
        e = path-r.reference;
        r.errorM(:,k) = hypot(e(:,1),e(:,2));
        r.errorRad(:,k) = atan2(sin(e(:,3)),cos(e(:,3)));
    end
    rmsCols = @(v) sqrt(mean(v(2:end,:).^2,1))';
    r.summary = table(method,100*rmsCols(r.errorM),100*r.errorM(end,:)',...
        rad2deg(rmsCols(r.errorRad)),[0;sum(~r.accepted,1)'],...
        'VariableNames',{'method','positionCm','endCm','yawDeg','rejected'});
    r.compare = geometry(r);
    [r.probe,r.views,r.sweep] = shiftedSeeds(scan,r.reference,map);
    if nargout==0, disp(r.summary), disp(r.compare), disp(r.probe), end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    fig = draw(r,map,visible);
end

function r = follow(scan,step,map,initial)
    n = size(step,1);
    path = repmat(initial,n+1,1);
    r.path = struct('odometry',path,'frame',path,'map',path);
    r.accepted = false(n,2);
    r.rmsM = nan(n,2);
    r.ratio = zeros(n,2);
    for k = 1:n
        z = scan.range(k+1,:);
        r.path.odometry(k+1,:) = composePose(r.path.odometry(k,:),step(k,:));

        % In a moving frame ICP solves only for the relative displacement.
        previous = lab.racing.icp_map(scan.angle,scan.range(k,:));
        [move,a] = lab.racing.icp_match(previous,step(k,:),scan.angle,z);
        r.path.frame(k+1,:) = composePose(r.path.frame(k,:),move);

        % In the fixed map ICP directly estimates the world rear-axle pose.
        prediction = composePose(r.path.map(k,:),step(k,:));
        [pose,b] = lab.racing.icp_match(map,prediction,scan.angle,z);
        r.path.map(k+1,:) = pose;
        r.accepted(k,:) = [a.ok b.ok];
        r.rmsM(k,:) = [a.rms b.rms];
        r.ratio(k,:) = [a.ratio b.ratio];
    end
end

function next = composePose(last,step)
    c = cos(last(3));
    s = sin(last(3));
    next = last+[step(1:2)*[c s;-s c] step(3)];
end

function comparison = geometry(r)
    region = ["straight";"bend"];
    start = [8;10.2];
    stop = [9.6;11.6];
    ratio = zeros(2,1);
    fitCm = zeros(2,1);
    positionCm = zeros(2,1);
    for k = 1:2
        keep = r.t(2:end)>=start(k) & r.t(2:end)<=stop(k);
        rows = find(keep)+1;
        ratio(k,1) = median(r.ratio(keep,2));
        fitCm(k,1) = 100*sqrt(mean(r.rmsM(keep,2).^2));
        positionCm(k,1) = 100*sqrt(mean(r.errorM(rows,3).^2));
    end
    comparison = table(region,start,stop,ratio,fitCm,positionCm);
end

function [probe,view,sweep] = shiftedSeeds(scan,reference,map)
    % This bench test uses truth only to place controlled initial errors.
    % No output of the test is fed back into any of the three trajectories.
    times = [8.40 10.80];
    sweep.initialCm = (-12:2:12)';
    sweep.finalCm = zeros(numel(sweep.initialCm),4);
    values = zeros(4,7);
    view = repmat(struct('walls',[],'beams',[],'near',[]),1,2);
    for j = 1:2
        k = find(abs(scan.t-times(j))<1e-8);
        x = reference(k,:);
        c = cos(x(3));
        s = sin(x(3));
        basis = [c -s;s c];
        view(j).walls = (map.xy-x(1:2))*basis;
        view(j).beams = lab.racing.scan_points(zeros(numel(scan.angle),3),...
            scan.angle,scan.range(k,:)',map.mount);
        view(j).near = scan.range(k,:)'<=1.60;
        for m = 1:2
            id = 2*(j-1)+m;
            range = scan.range(k,:);
            if m==1, range(~view(j).near) = NaN; end
            for i = 1:numel(sweep.initialCm)
                seed = x+sweep.initialCm(i)/100*[c s 0];
                [estimate,info] = lab.racing.icp_match(map,seed,scan.angle,range);
                errorCm = 100*(estimate(1:2)-x(1:2))*basis;
                sweep.finalCm(i,id) = errorCm(1);
            end
            values(id,:) = [times(j) info.n info.ratio 100*info.rms errorCm info.ok];
        end
    end
    probe = array2table(values,'VariableNames',...
        {'t','pairs','ratio','fitCm','forwardCm','leftCm','accepted'});
    probe.beams = repmat(["near";"all"],2,1);
end

function fig = draw(r,map,visible)
    [fig,ax,c] = lesson_figure(visible,"3.8   One lidar tape, two alignment targets",...
        ["A   Estimated rear-axle paths" "B   Drift since the start" "C   Wall directions in view"...
         "D   Straight at 8.40 s" "E   Bend at 10.80 s" "F   Same frame, shifted seed"]);
    grey = [.72 .75 .78];
    plot(ax(1),map.xy(:,1),map.xy(:,2),'.','Color',grey,'MarkerSize',3,'HandleVisibility','off')
    plot(ax(1),r.reference(:,1),r.reference(:,2),'Color',c(3,:),'LineWidth',2.8)
    plot(ax(1),r.path.frame(:,1),r.path.frame(:,2),'Color',c(1,:),'LineWidth',1.5)
    plot(ax(1),r.path.map(:,1),r.path.map(:,2),'--','Color',c(2,:),'LineWidth',1.3)
    axis(ax(1),'equal')
    xlim(ax(1),[-24 -3]), ylim(ax(1),[-5 10])
    xlabel(ax(1),'World x (m)'), ylabel(ax(1),'World y (m)')
    key(ax(1),["Truth" "Frame" "Map"])
    for j = 1:3
        idx = [4 1 2];
        plot(ax(2),r.t,100*r.errorM(:,j),'Color',c(idx(j),:),'LineWidth',1.4)
    end
    key(ax(2),["Wheel + gyro" "Frame" "Map"])
    ylabel(ax(2),'Position error (cm)')
    plot(ax(3),r.t(2:end),r.ratio(:,2),'Color',c(3,:),'LineWidth',1.2)
    for j = 1:2
        k = find(abs(r.t-r.probe.t(2*j))<1e-8);
        plot(ax(3),r.t(k),r.ratio(k-1,2),'o','Color',c(j,:),'MarkerFaceColor',c(j,:))
        a = ax(j+3);
        v = r.views(j);
        plot(a,v.walls(:,1),v.walls(:,2),'.','Color',grey,'MarkerSize',5,'HandleVisibility','off')
        plot(a,v.beams(~v.near,1),v.beams(~v.near,2),'.','Color',c(3,:),'MarkerSize',7)
        plot(a,v.beams(v.near,1),v.beams(v.near,2),'.','Color',c(j,:),'MarkerSize',9)
        plot(a,0,0,'>','MarkerEdgeColor',c(3,:),'MarkerFaceColor','w','MarkerSize',7)
        axis(a,'equal')
        xlim(a,[-2.5 5.5]), ylim(a,[-3 3])
        xlabel(a,'Forward (m)'), ylabel(a,'Left (m)')
        key(a,["Far" "Near" "Rear axle"])
    end
    ylabel(ax(3),'Weak / strong eigenvalue')
    for a = ax(2:3), xlabel(a,'Simulation time (s)'), xlim(a,[0 17.4]), end
    a = ax(6);
    styles = ["-" "--" "-" "--"];
    for j = 1:4
        plot(a,r.sweep.initialCm,r.sweep.finalCm(:,j),styles(j),'Color',c(ceil(j/2),:),'LineWidth',1.7)
    end
    xlabel(a,'Initial forward error (cm)'), ylabel(a,'Final forward error (cm)')
    legend(a,["Straight, near" "Straight, all" "Bend, near" "Bend, all"],...
        'Location','southoutside','NumColumns',2,'Box','off')
end

function key(a,labels)
    legend(a,labels,'Orientation','horizontal','Location','southoutside','Box','off')
end
