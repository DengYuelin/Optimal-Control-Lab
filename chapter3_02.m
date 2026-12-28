function [r,fig] = chapter3_02(visible,folder)
    % CHAPTER3_02   Separate sensor mounting error from timestamp error.
    % r = chapter3_02(false); disp(r.summary); disp(r.calibration)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = ''; end
    [~,truth,scan] = lab.racing.sensing_log(folder);
    p = lab.racing.scenario();
    % This is a calibration bench. Freeze the pose and the map, not a
    % localization algorithm. No absolute pose is used in lesson 3.4.
    pose = truth{:,["xR","yR","psi"]};
    mount = [p.lr+p.lidarX 0 0];
    j = round(scan.t/p.dt)+1;
    assert(all(scan.range>0 & scan.range<30) && max(abs(truth.t(j)-scan.t))<1e-8,...
        'lab:Scan','The archived calibration window requires valid, simultaneous returns.')
    edges = wallSamples(p);
    r.lesson = 2;
    r.mount = mount;
    r.scan = scan;
    r.rear = pose(unique(j),:);
    r.edges = edges;
    names = ["nominal";"origin";"yaw";"clock"];
    % Each row changes only one assumption. poseLag is a positive age.
    forward = [mount(1);p.lidarX;mount(1);mount(1)];
    yawDeg = [0;0;2;0];
    poseLagMs = [0;0;0;40];
    r.xy = zeros(height(scan),2,4);
    r.wallM = zeros(height(scan),4);
    for i = 1:4
        row = j-round(poseLagMs(i)/(1000*p.dt));
        r.xy(:,:,i) = lab.racing.scan_points(pose(row,:),scan.angle,scan.range,...
            [forward(i) 0 deg2rad(yawDeg(i))]);
        [~,r.wallM(:,i)] = dsearchn(edges,r.xy(:,:,i));
    end
    r.shiftM = reshape(vecnorm(r.xy-r.xy(:,:,1),2,2),height(scan),4);
    rmsCm = @(x) 100*sqrt(mean(x.^2,1))';
    r.summary = table(names,forward,yawDeg,poseLagMs,rmsCm(r.shiftM),rmsCm(r.wallM),...
        'VariableNames',{'caseId','forwardM','yawDeg','poseLagMs','shiftCm','wallCm'});

    % Fit two independent one-factor corrections against the same static
    % wall. Use only the first 20 frames for selection, then freeze.
    fit = scan.t<16.60;
    held = ~fit;
    r.yawCorrections = (-4:.25:4)';
    r.clockCorrections = (-40:10:80)';
    r.yawCost = sweep(pose,j,scan,edges,fit,mount(1),2+r.yawCorrections,0*r.yawCorrections);
    r.clockCost = sweep(pose,j,scan,edges,fit,mount(1),0*r.clockCorrections,...
        round((r.clockCorrections-40)/(1000*p.dt)));
    [~,a] = min(r.yawCost);
    [~,b] = min(r.clockCost);
    angleCorrection = r.yawCorrections(a);
    timeCorrection = r.clockCorrections(b);
    fixedYaw = lab.racing.scan_points(pose(j(held),:),scan.angle(held),scan.range(held),...
        [mount(1) 0 deg2rad(2+angleCorrection)]);
    row = j(held)+round((timeCorrection-40)/(1000*p.dt));
    fixedTime = lab.racing.scan_points(pose(row,:),scan.angle(held),scan.range(held),mount);
    [~,yawDist] = dsearchn(edges,fixedYaw);
    [~,timeDist] = dsearchn(edges,fixedTime);
    r.calibration = table(["yaw";"clock"],[angleCorrection;timeCorrection],["deg";"ms"],...
        rmsCm(r.wallM(held,3:4)),rmsCm([yawDist timeDist]),...
        'VariableNames',{'caseId','correction','unit','beforeCm','afterCm'});
    if nargout==0, disp(r.summary); disp(r.calibration); end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    [fig,ax,c] = lesson_figure(visible,"3.2   One bend, three ways to stack the same 40 scans",...
        ["A   Aligned" "B   Mount yaw +2 deg" "C   Pose 40 ms too old" ...
         "D   Displacement of the same return" "E   Correct mount yaw" "F   Correct pose time"]);
    for i = 1:3
        id = [1 3 4];
        k = id(i);
        plot(ax(i),edges(:,1),edges(:,2),'.','Color',[.64 .67 .70],'MarkerSize',7)
        plot(ax(i),r.xy(:,1,k),r.xy(:,2,k),'.','Color',c(1+(i==1),:),'MarkerSize',4)
        plot(ax(i),r.rear(:,1),r.rear(:,2),'-','Color',c(3,:),'LineWidth',1.6)
        axis(ax(i),'equal')
        xlim(ax(i),[-9 -4]), ylim(ax(i),[1.2 6.8])
        xlabel(ax(i),'World x (m)'), ylabel(ax(i),'World y (m)')
        title(ax(i),[string(ax(i).Title.String);compose("Wall RMS %.2f cm",r.summary.wallCm(k))])
    end
    scatter(ax(4),scan.range,100*r.shiftM(:,4),4,c(4,:),'filled')
    [rho,order] = sort(scan.range);
    plot(ax(4),rho,100*r.shiftM(order,3),'Color',c(1,:),'LineWidth',1.8)
    yline(ax(4),100*p.lr,'--','Color',c(3,:),'LineWidth',1.4)
    xlabel(ax(4),'Range (m)'), ylabel(ax(4),'Shift from aligned (cm)')
    legend(ax(4),["Old pose","Yaw","Origin"],'Location','northwest','Box','off')
    plot(ax(5),r.yawCorrections,r.yawCost,'o-','Color',c(1,:),'MarkerSize',3,'LineWidth',1.4)
    plot(ax(6),r.clockCorrections,r.clockCost,'o-','Color',c(4,:),'MarkerSize',4,'LineWidth',1.4)
    xline(ax(5),angleCorrection,':','Color',c(3,:),'LineWidth',1.6)
    xline(ax(6),timeCorrection,':','Color',c(3,:),'LineWidth',1.6)
    xlabel(ax(5),'Yaw correction (deg)'), xlabel(ax(6),'Time correction (ms)')
    for i = 5:6, ylabel(ax(i),'Wall RMS on first 20 scans (cm)'); end
end

function xy = wallSamples(p)
    % Midpoints of pixel faces separating occupied and unoccupied cells.
    [iy,ix] = find(diff(p.wall,1,2));
    [jy,jx] = find(diff(p.wall,1,1));
    xy = p.origin+p.cell*[ix iy-.5;jx-.5 jy];
end

function cost = sweep(pose,j,scan,edges,fit,x,yaw,offset)
    row = j(fit);
    bearing = scan.angle(fit);
    rho = scan.range(fit);
    cost = zeros(size(yaw));
    for k = 1:numel(yaw)
        xy = lab.racing.scan_points(pose(row+offset(k),:),bearing,rho,[x 0 deg2rad(yaw(k))]);
        [~,distance] = dsearchn(edges,xy);
        cost(k) = 100*sqrt(mean(distance.^2));
    end
end
