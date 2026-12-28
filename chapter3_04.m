function [r,fig] = chapter3_04(visible,folder,gyroBias,accelBias)
    % CHAPTER3_04   Dead reckoning from the 2.20 start, with no pose updates.
    % r = chapter3_04(false); disp(r.summary)
    % r = chapter3_04(false,'',0,0);  % remove both injected biases
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = ''; end
    if nargin<3, gyroBias = .01; end
    if nargin<4, accelBias = .02; end
    [z,truth] = lab.racing.sensing_log(folder);
    r.lesson = 4;
    r.t = z.t;
    r.gyroBias = gyroBias;
    r.accelBias = accelBias;
    [r.path,r.deltaHat,r.counts] = lab.racing.dead_reckoning(z,gyroBias,accelBias);

    % Scoring starts here. No heading, position, lateral speed, lap geometry
    % or true wheel angle was used to propagate the five paths.
    p = lab.racing.sim1_parameters();
    r.reference = relativePose([truth.xR truth.yR unwrap(truth.psi)],(1:height(z))',1);
    r.width = p.width;
    r.rearLateral = truth.vy-p.lr*z.gyroZ;
    r.wheelMaxRad = max(abs(r.deltaHat-truth.delta));
    ids = ["bicycle";"gyro";"gyroBias";"imu";"imuBias"];
    r.window = round(1/p.dt);
    last = (1+r.window:height(z))';
    first = last-r.window;
    target = relativePose(r.reference,last,first);
    crossing = NaN(numel(ids),1);
    for i = 1:numel(ids)
        path = r.path.(ids(i));
        d = path-r.reference;
        local = relativePose(path,last,first)-target;
        r.positionM(:,i) = hypot(d(:,1),d(:,2));
        r.yawRad(:,i) = d(:,3); % continuous accumulated turn, including full rotations
        r.localM(:,i) = hypot(local(:,1),local(:,2));
        k = find(r.positionM(:,i)>r.width,1);
        if ~isempty(k), crossing(i) = z.t(k); end
    end
    r.summary = table(ids,100*sqrt(mean(r.localM.^2,1))',r.positionM(end,:)',...
        max(r.positionM,[],1)',rad2deg(r.yawRad(end,:))',crossing,...
        'VariableNames',{'method','oneSecRmsCm','endM','peakM','turnErrorDeg','firstWidthS'});
    if nargout==0, disp(r.summary); end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    fig = draw(r,visible);
end

function delta = relativePose(x,last,first)
    % Compare a displacement in its OWN starting frame. This removes any
    % earlier position and yaw offset without ever resetting the estimator.
    v = x(last,:)-x(first,:);
    c = cos(x(first,3));
    s = sin(x(first,3));
    delta = [c.*v(:,1)+s.*v(:,2), -s.*v(:,1)+c.*v(:,2), v(:,3)];
end

function fig = draw(r,visible)
    [fig,ax,c] = lesson_figure(visible,"3.4   How far can the car travel without a pose fix?",...
        ["A   From the same starting pose" "B   Turn inferred from steering" ...
         "C   Every 1 s in its own frame" "D   Integrated gyro error" ...
         "E   Wheel speed and gyro" "F   Accelerometer and gyro only"]);
    colors = c([1 2 4 3 1],:);
    plot(ax(1),r.reference(:,1),r.reference(:,2),'-','Color',c(3,:),'LineWidth',2.4)
    plot(ax(1),r.path.bicycle(:,1),r.path.bicycle(:,2),'-','Color',c(1,:),'LineWidth',1.5)
    plot(ax(1),r.path.gyro(:,1),r.path.gyro(:,2),'--','Color',c(2,:),'LineWidth',1.6)
    plot(ax(1),0,0,'ko','MarkerFaceColor','w','HandleVisibility','off')
    axis(ax(1),'equal')
    axis(ax(1),'padded')
    xlabel(ax(1),'Start frame x (m)'), ylabel(ax(1),'Start frame y (m)')
    legend(ax(1),["Truth" "Bicycle" "Wheel + gyro"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')
    plot(ax(2),r.t,rad2deg(r.reference(:,3)),'Color',c(3,:),'LineWidth',2)
    plot(ax(2),r.t,rad2deg(r.path.bicycle(:,3)),'Color',c(1,:),'LineWidth',1.5)
    legend(ax(2),["Truth" "Bicycle"],'Location','southwest','Box','off')
    ylabel(ax(2),'Accumulated turn (deg)')
    barh(ax(3),r.summary.oneSecRmsCm,'FaceColor','flat','CData',colors)
    set(ax(3),'YTick',1:5,'YTickLabel',["Bicycle" "Wheel + gyro" "Biased gyro" "IMU" "Biased accel."],...
        'YDir','reverse','XGrid','on','YGrid','off')
    value = r.summary.oneSecRmsCm;
    text(ax(3),value+.012*max(value),(1:numel(value))',compose("%.2f",value),'FontSize',9)
    xlim(ax(3),[0 max(value)*1.24])
    xlabel(ax(3),'1 s displacement RMS error (cm)')
    for i = 2:3
        plot(ax(4),r.t,rad2deg(r.yawRad(:,i)),'Color',colors(i,:),'LineWidth',1.6)
        plot(ax(5),r.t,r.positionM(:,i),'Color',colors(i,:),'LineWidth',1.6)
        plot(ax(6),r.t,r.positionM(:,i+2),'Color',colors(i+2,:),'LineWidth',1.6)
    end
    for i = [2 4:6]
        xlabel(ax(i),'Time since start (s)'), xlim(ax(i),[0 r.t(end)])
    end
    for i = 5:6
        yline(ax(i),r.width,':','Car width','HandleVisibility','off','LineWidth',1.3)
        ylabel(ax(i),'Position error (m)')
        ylim(ax(i),[0 1.15*max([r.width;max(r.positionM(:,2:5),[],2)])])
    end
    ylabel(ax(4),'Heading error (deg)')
    for i = 4:5
        legend(ax(i),["INI gyro" compose("Bias %+.3g rad/s",r.gyroBias)],'Location','northwest','Box','off')
    end
    legend(ax(6),["INI IMU" compose("Bias %+.3g m/s^2",r.accelBias)],'Location','northwest','Box','off')
end
