function [r,fig] = chapter3_18(visible)
    % CHAPTER3_18   Check metric station, schedule spacing and seam handoff.
    % r = chapter3_18(false); disp(r.summary); disp(r.rejections)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    road = lab.racing.learned_track();
    [plan,xy] = lab.racing.lap_plan(road.geom,.75);
    % Put the seam inside a tight turn to make a frozen lookup observable.
    [~,seam] = max(abs(plan(:,3)));
    xy = circshift(xy,1-seam,1);
    packet = lab.racing.route_packet(xy,road.grid,true,3.4);
    t = lab.racing.route_tracker(packet);
    r.lesson = 18;
    r.packet = packet;
    r.tracker = t;
    % A variable-rate producer saves bandwidth in the first third.
    n = size(t.schedule,1);
    cut = 1+3*floor((n-1)/9);
    ids = [1:3:cut cut+1:n];
    thin = t.schedule(ids,:);
    aligned = [t.s interp1(thin(:,1),thin(:,2:end),t.s)];
    r.retained = ids;
    r.s = t.s;
    r.schedule = thin;
    r.command = zeros(n,3);
    for i = 1:n
        % All consumers see the same zero deviation and actual wheel.
        wheel = t.schedule(i,2);
        r.command(i,:) = [lab.racing.track_step(t.schedule,t.s(i),0,0,wheel,t.p) ...
            lab.racing.track_step(thin,t.s(i),0,0,wheel,t.p) ...
            lab.racing.track_step(aligned,t.s(i),0,0,wheel,t.p)];
    end
    err = r.command(:,2:3)-r.command(:,1);
    r.summary = table(["uniformAssumed";"metricResample"],...
        sqrt(mean(err.^2,1))',max(abs(err),[],1)',...
        'VariableNames',{'method','rmsRad','peakRad'});
    [~,r.focus] = max(abs(err(:,1)));
    r.offset = (-10:24)'*.04*1.6;
    s = packet.rows(end,1)+r.offset;
    r.wrap = lab.racing.opt_at(packet.rows,s,true);
    r.clamp = lab.racing.opt_at(packet.rows,s,false);
    r.seamError = max(abs(r.wrap(:,11)-r.clamp(:,11)));
    names = ["fresh";"oldMap";"oldPlan";"timeout";"reversed";"wrongUnits";...
        "openSeam";"narrow";"oversteer";"tooFast";"corrupt"];
    reason = strings(size(names));
    for i = 1:numel(names)
        q = packet;
        switch names(i)
            case "oldMap", q.mapId = 0;
            case "oldPlan", q.version = 0;
            case "timeout", q.until = 1;
            case "reversed", q.rows(:,4) = q.rows(:,4)+pi;
            case "wrongUnits", q.rows(:,1) = q.rows(:,1)*100;
            case "openSeam", q.rows(end,5) = 0;
            case "narrow", q.rows(3,6) = .05;
            case "oversteer", q.rows(3,11) = .6;
            case "tooFast", q.rows(3,10) = 10;
            case "corrupt", q.rows(3,4) = NaN;
        end
        reason(i) = lab.racing.route_check(q,1,1,1);
    end
    r.rejections = table(names,reason);
    if nargout==0, disp(r.summary); disp(r.rejections); end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    [fig,ax,c] = lesson_figure(visible,"3.18   One plan, three ways to read it",...
        ["A   Samples in the gain table" "B   Steering on the same car" ...
         "C   Steering error after resampling" "D   Crossing the lap seam"]);
    stairs(ax(1),thin(1:end-1,1),diff(thin(:,1))*100,'Color',c(1,:),'LineWidth',1.6)
    yline(ax(1),t.s(2)*100,'--','Color',c(2,:),'LineWidth',1.6)
    xlabel(ax(1),'Station (m)'), ylabel(ax(1),'Interval (cm)'), ylim(ax(1),[0 18])
    legend(ax(1),["Received" "Resampled"],'Box','off')
    colors = c([3 1 2],:);
    for i = [2 1 3]
        style = '-';
        if i==3, style = '--'; end
        plot(ax(2),r.s,r.command(:,i),style,'LineWidth',1.6,'Color',colors(i,:))
    end
    xlim(ax(2),[max(0,r.s(r.focus)-3) min(r.s(end),r.s(r.focus)+3)])
    xlabel(ax(2),'Station (m)'), ylabel(ax(2),'Wheel target (rad)')
    legend(ax(2),["Wrong index" "Original" "Resampled"],'Location','southoutside','Orientation','horizontal','Box','off')
    plot(ax(3),r.s,1000*err(:,2),'Color',c(2,:),'LineWidth',1.3)
    xlabel(ax(3),'Station (m)'), ylabel(ax(3),'Target error (mrad)')
    stairs(ax(4),r.offset,r.clamp(:,11),'Color',c(1,:),'LineWidth',2)
    stairs(ax(4),r.offset,r.wrap(:,11),'--','Color',c(2,:),'LineWidth',2)
    xline(ax(4),0,':')
    ylim(ax(4),[min(r.wrap(:,11))-.02 max(r.wrap(:,11))+.02])
    xlabel(ax(4),'Distance from seam (m)'), ylabel(ax(4),'Feedforward (rad)')
    legend(ax(4),["Clamped" "Periodic"],'Location','southoutside','Orientation','horizontal','Box','off')
end
