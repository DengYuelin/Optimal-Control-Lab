function [r,fig] = chapter3_07(visible,commonStd,seed)
    % CHAPTER3_07   Two virtual IMUs on the same sim1 chassis (discussion).
    % r = chapter3_07(false); disp(r.summary); disp(r.confidence)
    % r = chapter3_07(false,0);  % remove the shared gyro noise only
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, commonStd = .020; end
    if nargin<3, seed = 3701; end
    validateattributes(commonStd,{'double'},{'scalar','real','finite','nonnegative'})
    p = lab.racing.sim1_parameters();
    h = p.dt;
    [z,truth] = lab.racing.sensing_log();
    j = find(z.t>=14.20 & z.t<17.40);
    r.lesson = 7;
    r.t = z.t([j;j(end)+1]);
    stream = RandStream('mt19937ar','Seed',seed);
    % Only the simulation and scoring stages see the archived ideal channels.
    [a,target] = packets(z,j,p,stream,commonStd);
    r.packet = a;
    r.reference = unwrap(truth.psi([j;j(end)+1]))-truth.psi(j(1));
    % A teaching source of noisy relative heading at 10 Hz, as in 3.5.
    fixStd = .01;
    fixes = nan(numel(j),1);
    fixes(10:10:end) = r.reference(11:10:end)+fixStd*randn(stream,numel(j)/10,1);
    r.fixes = fixes;
    w = a.V\ones(2,1);
    w = w/sum(w);
    r.weights = w;
    g = a.gyro-mean(a.rest,1);
    r.rates = [g(:,1) mean(a.byArrival,2) mean(a.gyro,2) g*w];
    r.angle = [zeros(1,4);h*cumsum(r.rates,1)];
    r.idealAngle = [0;h*cumsum(target.rate)];
    r.errorDeg = rad2deg(r.angle-r.reference);
    r.sensorDeg = rad2deg(r.angle-r.idealAngle);
    r.straight = r.t(1:end-1)<15.50;
    err = r.rates-target.rate;
    rmsCol = @(x) sqrt(mean(x.^2,1))';
    r.summary = table(["singleA";"arrivalMean";"sameTimeMean";"calibratedPair"],...
        rmsCol(err(r.straight,:)),rmsCol(err(~r.straight,:)),...
        max(abs(r.sensorDeg),[],1)',r.sensorDeg(end,:)',r.errorDeg(end,:)',...
        'VariableNames',{'method','straightRadS','turnRadS','peakSensorDeg','endSensorDeg','endIniDeg'});

    % Body-plane accelerations at the front mount, then the rear axle.
    % One older aligned reading supplies the initial angular difference.
    y = [a.previous-mean(a.rest,1);g]*w;
    q = y(2:end);
    shifted = a.front*a.rotation';
    rear = shifted-a.arm*[-q.^2 diff(y)/h];
    r.rear = target.rear;
    r.accel = cat(3,a.aRear,a.front,shifted,rear);
    ae = r.accel-r.rear;
    r.mount = table(["rearA";"frontB";"rotatedB";"compensatedB"],...
        squeeze(sqrt(mean(ae(:,1,:).^2,1))),squeeze(sqrt(mean(ae(:,2,:).^2,1))),...
        'VariableNames',{'method','forwardRms','leftRms'});

    % The independent-noise model keeps both marginal variances but ignores
    % covariance. Same readings, same weights, different confidence.
    variance = [w'*diag(diag(a.V))*w;w'*a.V*w];
    k = (0:numel(j))';
    r.sigmaDeg = rad2deg(h*sqrt((k+k.^2/size(a.rest,1))*variance'));
    r.confidence = table(["ignoreCross";"full"],sqrt(variance),r.sigmaDeg(end,:)',...
        erf(sqrt(2*variance/variance(2))),...
        'VariableNames',{'model','rateStd','endStdDeg','twoSigmaCoverage'});

    % Retain the same heading packets across the precombined, separate-bias
    % and channel-loss experiments. Neither branch receives true pose.
    r.pre = lab.racing.imu_heading(h,a.gyro*w,a.rest*w,w'*a.V*w,fixes,fixStd);
    r.joint = lab.racing.imu_heading(h,a.gyro,a.rest,a.V,fixes,fixStd);
    lost = a.gyro;
    lost(r.t(1:end-1)>=16.20,1) = NaN;
    r.loss = lab.racing.imu_heading(h,lost,a.rest,a.V,fixes,fixStd);
    r.biasStep = .01;
    r.common = lab.racing.imu_heading(h,a.gyro+r.biasStep,a.rest,a.V,fixes,fixStd);
    r.commonOpen = lab.racing.imu_heading(h,a.gyro+r.biasStep,a.rest,a.V,nan(size(fixes)),fixStd);
    r.filteredDeg = rad2deg([r.pre.state(:,1) r.joint.state(:,1) r.loss.state(:,1) ...
        r.commonOpen.state(:,1) r.common.state(:,1)]-r.reference);
    r.filterScore = table(["pre";"joint";"lossA";"commonOpen";"commonFix"],...
        rmsCol(r.filteredDeg(2:end,:)),r.filteredDeg(end,:)',...
        'VariableNames',{'method','iniRmsDeg','endIniDeg'});
    if nargout==0, disp(r.summary), disp(r.mount), disp(r.confidence), disp(r.filterScore), end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    fig = draw(r,visible);
end

function [a,target] = packets(z,j,p,stream,commonStd)
    % INI's simulated IMU is at p.imuX. Transfer the ideal acceleration to
    % each new mount BEFORE adding independent sensor noise and shared noise.
    a.arm = .20;
    a.rotation = [0 -1;1 0];
    a.delaySteps = 3;
    a.bias = [.010 -.020];
    a.independent = [.008 .012];
    a.commonStd = commonStd;
    a.V = diag(a.independent.^2)+commonStd^2*ones(2);
    white = @(n) randn(stream,n,2).*a.independent+commonStd*randn(stream,n,1);
    a.rest = white(100)+a.bias;
    d = a.delaySteps;
    window = (j(1)-d:j(end))';
    gyro = z.gyroZ(window)+white(numel(window))+a.bias;
    a.previous = gyro(d,:);
    a.gyro = gyro(d+1:end,:);
    a.byArrival = [a.gyro(:,1) gyro(1:end-d,2)];
    target.rate = z.gyroZ(j);
    perMetre = [-target.rate.^2 (target.rate-z.gyroZ(j-1))/p.dt];
    target.rear = [z.ax(j) z.ay(j)]-p.imuX*perMetre;
    a.aRear = target.rear+.06*randn(stream,numel(j),2);
    a.front = (target.rear+a.arm*perMetre)*a.rotation+.06*randn(stream,numel(j),2);
end

function fig = draw(r,visible)
    [fig,ax,c] = lesson_figure(visible,"3.7   Two IMUs on one car",...
        ["A   Entering the last bend" "B   Front IMU in body axes" "C   Heading drift from sensors" ...
         "D   A shared noise source" "E   Separate gyro bias estimates" "F   A common bias after setup"]);
    t = r.t;
    plot(ax(1),t(1:end-1),r.rates(:,2),'Color',c(1,:),'LineWidth',1.2)
    plot(ax(1),t(1:end-1),r.rates(:,4),'Color',c(2,:),'LineWidth',1.5)
    xline(ax(1),15.50,':','HandleVisibility','off')
    ylabel(ax(1),'Yaw rate (rad/s)')
    plot(ax(2),t(1:end-1),r.accel(:,1,3)-r.rear(:,1),'Color',c(1,:),'LineWidth',1.1)
    plot(ax(2),t(1:end-1),r.accel(:,1,4)-r.rear(:,1),'Color',c(2,:),'LineWidth',1.2)
    ylabel(ax(2),'Forward error at rear axle (m/s^2)')
    colors = c([4 1 3 2],:);
    for k = [1 2 4]
        plot(ax(3),t,r.sensorDeg(:,k),'Color',colors(k,:),'LineWidth',1.5)
    end
    ylabel(ax(3),'Relative to ideal integration (deg)')
    for k = 1:2
        plot(ax(4),t,2*r.sigmaDeg(:,k),'Color',c(k,:),'LineWidth',1.8)
    end
    ylabel(ax(4),'Two standard deviations (deg)')
    for k = 1:2
        plot(ax(5),t,r.joint.state(:,k+1),'Color',c(k+1,:),'LineWidth',1.6)
        yline(ax(5),r.packet.bias(k),':','Color',c(k+1,:),'HandleVisibility','off')
    end
    limits = [min([r.packet.bias; r.joint.state(:,2:3)],[],'all') ...
        max([r.packet.bias; r.joint.state(:,2:3)],[],'all')];
    ylim(ax(5),limits+[-1 1]*.12*diff(limits))
    ylabel(ax(5),'Estimated gyro bias (rad/s)')
    plot(ax(6),t,r.filteredDeg(:,4),'Color',c(1,:),'LineWidth',1.5)
    plot(ax(6),t,r.filteredDeg(:,5),'Color',c(2,:),'LineWidth',1.5)
    ylabel(ax(6),'Heading error vs INI (deg)')
    labels = {["Arrival mean" "Aligned pair"],["Rotation only" "With arm"],...
        ["A" "Raw mean" "Calibrated"],["Ignore covariance" "Full"],...
        ["A" "B"],["Gyros" "With 10 Hz fixes"]};
    for k = 1:6
        xlim(ax(k),[t(1) t(end)])
        xlabel(ax(k),'Time (s)')
        legend(ax(k),labels{k},'Location','southoutside','Orientation','horizontal','Box','off')
    end
end
