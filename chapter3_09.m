function [r,fig] = chapter3_09(visible,folder,threshold)
    % CHAPTER3_09   Find a lost pose and close the loop through the 2.6 C++ tracker.
    % r = chapter3_09(false); disp(r.summary); disp(r.tracking)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = ''; end
    if nargin<3, threshold = .14; end
    validateattributes(threshold,{'double'},{'scalar','real','finite','positive'})
    [z,truth,scans] = lab.racing.lidar_log(folder);
    step = lab.racing.icp_motion(z);
    map = lab.racing.icp_map();
    field = lab.racing.likelihood_field();
    p = lab.racing.scenario();
    r.lesson = 9;
    r.threshold = threshold;
    r.nGrid = size(field.grid,1);
    r.start = (0:3:15)';
    r.time = (0:40)'*p.Ts;
    r.badPrior = p.x0(1:3);   % origin of the separate lesson 2.6 experiment
    r.methods = ["nearICP";"lostICP";"globalPF";"recovery"];
    reference = truth{1:4:end,["xR","yR","psi"]};
    r.recoveryS = NaN(numel(r.start),4);
    r.wrong = false(numel(r.start),4);
    r.endM = zeros(numel(r.start),4);
    r.alarmS = NaN(numel(r.start),1);
    filterTime = NaN(numel(r.start),4);
    filterWrong = false(numel(r.start),4);
    accepted = zeros(numel(r.start),4);
    received = zeros(numel(r.start),4);
    for i = 1:numel(r.start)
        k = round(r.start(i)/p.Ts)+(1:numel(r.time));
        frame = struct('t',r.time,'angle',scans.angle,'range',scans.range(k,:));
        % A privileged near-start control, compared to an unrelated initial
        % pose in every other local run. No subsequent pose updates from truth.
        prior = [reference(k(1),:)+[.10 -.07 .04];r.badPrior];
        streams.cold = RandStream('mt19937ar','Seed',3900+i);
        streams.reset = RandStream('mt19937ar','Seed',4900+i);
        a = lab.racing.relocalize(frame,step(k(1:end-1),:),prior,map,field,streams,threshold);
        block = (1+4*(k(1)-1)):(1+4*(k(end)-1));
        a.filter = lab.racing.recovery_filter(z(block,:),r.badPrior,a.pose(:,:,2:3),a.accept(:,2:3));
        a.truth = reference(k,:);
        e = a.pose-a.truth;
        a.errorM = reshape(hypot(e(:,1,:),e(:,2,:)),[],4);
        yaw = reshape(e(:,3,:),[],4);
        a.errorDeg = abs(rad2deg(atan2(sin(yaw),cos(yaw))));
        r.alarmS(i) = a.alarm;
        r.endM(i,:) = a.errorM(end,:);
        [r.recoveryS(i,:),r.wrong(i,:)] = score(r.time,a.errorM,a.errorDeg,a.accept);
        e = a.filter.pose-a.truth;
        a.filter.errorM = reshape(hypot(e(:,1,:),e(:,2,:)),[],4);
        yaw = reshape(e(:,3,:),[],4);
        a.filter.errorDeg = abs(rad2deg(atan2(sin(yaw),cos(yaw))));
        [filterTime(i,:),filterWrong(i,:)] = score(r.time,a.filter.errorM,a.filter.errorDeg,a.filter.accept);
        accepted(i,:) = sum(a.filter.accept,1);
        received(i,:) = sum(a.filter.received,1);
        r.trials(i) = a;
    end
    r.summary = table(r.methods,sum(isfinite(r.recoveryS),1)',sum(r.wrong,1)',...
        median(r.recoveryS,1,'omitnan')',median(r.endM,1)',...
        'VariableNames',{'method','found','wrongLocks','medianS','medianEndM'});
    r.filterSummary = table(["lostICP";"lostICP";"globalPF";"globalPF"],[Inf;16.27;Inf;16.27],...
        sum(received,1)',sum(accepted,1)',sum(isfinite(filterTime),1)',sum(filterWrong,1)',...
        median(filterTime,1,'omitnan')','VariableNames',{'source','gate','received','accepted','found','wrongLocks','medianS'});
    [r.tracking,r.runs] = lab.racing.localization_runs(folder);
    if nargout==0, disp(r.summary); disp(r.tracking); end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    fig = draw(r,map,visible);
end

function [time,locked] = score(t,position,yaw,accept)
    correct = accept & position<.20 & yaw<5;
    wrong = accept & (position>.50 | yaw>15);
    time = NaN(1,4);
    locked = any(movsum(wrong,[2 0],1)==3,1);
    for j = 1:4
        hit = find(movsum(correct(:,j),[2 0])==3,1);
        if ~isempty(hit), time(j) = t(hit); end
    end
end

function fig = draw(r,map,visible)
    [fig,ax,c] = lesson_figure(visible,"3.9   Which bend is this?",...
        ["A   Same scans, different priors" "B   Recovering from a wrong turn" ...
         "C   Checking the local match" "D   Six windows on one run" ...
         "E   Closed loop through the 2.6 tracker" "F   Two different errors"]);
    trial = r.trials(4);
    truth = trial.truth;
    plot(ax(1),map.xy(:,1),map.xy(:,2),'.','Color',[.66 .70 .74],...
        'MarkerSize',4,'HandleVisibility','off')
    plot(ax(1),truth(:,1),truth(:,2),'-','Color',c(3,:),'LineWidth',3)
    plot(ax(1),trial.pose(:,1,2),trial.pose(:,2,2),'-','Color',c(1,:),'LineWidth',1.8)
    plot(ax(1),trial.pose(:,1,4),trial.pose(:,2,4),'o','Color',c(2,:),'MarkerSize',4)
    axis(ax(1),'equal')
    xlim(ax(1),[-18 -9]), ylim(ax(1),[-6 3])
    xlabel(ax(1),'World x (m)'), ylabel(ax(1),'World y (m)')
    legend(ax(1),["Truth" "Lost ICP" "Recovery"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')
    colors = c([1 4 2],:);
    for i = 1:3
        plot(ax(2),r.time,trial.errorM(:,i+1),'Color',colors(i,:),'LineWidth',1.6)
    end
    set(ax(2),'YScale','log')
    yline(ax(2),.2,':','0.20 m','HandleVisibility','off')
    xlim(ax(2),[0 r.time(end)])
    xlabel(ax(2),'Time since 9.00 s (s)'), ylabel(ax(2),'Position error (m)')
    legend(ax(2),["Lost ICP" "Global PF" "Recovery"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')
    plot(ax(3),r.time,100*trial.costM,'Color',c(1,:),'LineWidth',1.8)
    yline(ax(3),100*r.threshold,'--','Threshold','Color',c(3,:))
    if isfinite(trial.alarm)
        xline(ax(3),trial.alarm,':',sprintf('Reset %.2f s',trial.alarm),'Color',c(2,:))
    end
    xlim(ax(3),[0 r.time(end)])
    xlabel(ax(3),'Time since 9.00 s (s)'), ylabel(ax(3),'Capped all-beam RMS (cm)')
    bars = bar(ax(4),[r.summary.found r.summary.wrongLocks],1);
    bars(1).FaceColor = c(2,:); bars(2).FaceColor = c(1,:);
    set(ax(4),'XTick',1:4,'XTickLabel',["Near" "Lost" "Global" "Recovery"])
    ylabel(ax(4),'Trials out of six'), ylim(ax(4),[0 6.5])
    legend(ax(4),["Localized" "Ever locked wrong"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')
    labels = ["Truth" "Odom" "5 Hz" "25 Hz"];
    for i = 1:4
        a = r.runs.(r.tracking.mode(i));
        plot(ax(5),a.s,100*a.ey,'LineWidth',1.4)
    end
    xlabel(ax(5),'True station (m)'), ylabel(ax(5),'True lateral offset (cm)')
    xlim(ax(5),[28 44])
    legend(ax(5),labels,'Location','southoutside','Orientation','horizontal','Box','off')
    bars = bar(ax(6),[r.tracking.poseCm r.tracking.trueCm],1);
    bars(1).FaceColor = c(4,:); bars(2).FaceColor = c(2,:);
    set(ax(6),'XTick',1:4,'XTickLabel',labels)
    ylabel(ax(6),'RMS error (cm)')
    legend(ax(6),["Position" "Tracking"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')
end
