function [r,fig] = chapter3_06(visible,folder,gate)
    % CHAPTER3_06   Recover a late pose without rewriting the controller's past.
    % r = chapter3_06(false); disp(r.summary); disp(r.timeline(1:6,:))
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = ''; end
    if nargin<3, gate = 16.27; end
    [packet,ref] = lab.racing.fusion_tape(folder);
    r.lesson = 6;
    r.gate = gate;
    r.t = packet.t;
    r.ref = ref;
    r.instant = lab.racing.fusion_ekf(packet);
    % A six-packet delay pattern. The second report arrives after the third.
    lag = [4;18;4;8;4;4];
    n = height(packet.fix);
    sample = packet.fix.stamp;
    packet.fix.arrival = sample + lag(1+mod((0:n-1)',numel(lag)));
    r.delayed = packet;
    r.arrival = lab.racing.fusion_ekf(packet,"arrival");
    r.aligned = lab.racing.fusion_ekf(packet);
    r.cleanGate = lab.racing.fusion_ekf(packet,"aligned",gate);
    spike = ismember(sample,1+[560 1020 1690]);
    packet.fix.pose(spike,:) = packet.fix.pose(spike,:)+[.7 -.3 .12];
    r.corrupted = packet;
    r.raw = lab.racing.fusion_ekf(packet);
    r.gated = lab.racing.fusion_ekf(packet,"aligned",gate);
    names = ["instant" "arrival" "aligned" "cleanGate" "raw" "gated"];
    rows = cell(numel(names),1);
    for i = 1:numel(names)
        [rows{i},r.err.(names(i))] = lab.racing.fusion_score(names(i),r.(names(i)),ref);
    end
    r.summary = vertcat(rows{:});
    t = r.t(sample);
    arrival = (packet.fix.arrival-1)*.01;
    overtaken = arrival>flipud(cummin(flipud(arrival)));
    r.timeline = table(t,arrival,overtaken,spike,r.gated.received,r.gated.nis,r.gated.accepted,...
        'VariableNames',{'sampleS','arrivalS','overtaken','spike','received','nis','accepted'});
    % A separate, archived actuator clock. No new estimates drove the actor.
    incident = chapter3_01(false);
    r.commands = incident.timeline(:,["t","acc","deliveryTime","brake","sourceTime"]);
    if nargout==0, disp(r.summary); disp(r.timeline(1:6,:)); end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    fig = draw(r,visible);
end

function fig = draw(r,visible)
    [fig,ax,c] = lesson_figure(visible,"3.6   A late measurement belongs to an earlier pose",...
        ["A   Packet order" "B   Same delayed fixes" "C   Innovation test" ...
         "D   Three corrupted fixes" "E   Prediction steps repeated" "F   Error at decision time"]);
    for i = 1:6
        x = [r.timeline.sampleS(i) r.timeline.arrivalS(i)];
        plot(ax(1),x,[i i],'-','Color',c(1+r.timeline.overtaken(i),:),'LineWidth',2.5)
    end
    plot(ax(1),r.timeline.sampleS(1:6),1:6,'o','Color',c(3,:),'LineWidth',1.3)
    plot(ax(1),r.timeline.arrivalS(1:6),1:6,'s','Color',c(3,:),'MarkerFaceColor',c(3,:))
    set(ax(1),'YDir','reverse','YTick',1:6,'YLim',[.4 6.6])
    xlim(ax(1),[0 .7]), ylabel(ax(1),'Packet number')
    xlabel(ax(1),'Time (s), circle to square')
    for i = 1:2
        clean = ["arrival" "aligned"];
        corrupt = ["raw" "gated"];
        plot(ax(2),r.t,100*r.err.(clean(i)).position,'Color',c(i,:),'LineWidth',1.2)
        plot(ax(4),r.t,100*r.err.(corrupt(i)).position,'Color',c(i,:),'LineWidth',1.2)
    end
    xlim(ax(2),[2 4]), xlim(ax(4),[0 17.4])
    for j = [2 4]
        ylabel(ax(j),'Position error (cm)'), xlabel(ax(j),'Time (s)')
    end
    legend(ax(2),["Use on arrival" "Replay"],'Location','southoutside','Box','off','Orientation','horizontal')
    legend(ax(4),["No gate" "Gate"],'Location','southoutside','Box','off','Orientation','horizontal')
    t = r.timeline;
    for i = 1:2
        mask = t.received & (t.accepted==(i==2));
        scatter(ax(3),t.sampleS(mask),max(t.nis(mask),1e-5),15,c(i,:),'filled')
    end
    if isfinite(r.gate), yline(ax(3),r.gate,'--','Gate','Color',c(3,:)); end
    set(ax(3),'YScale','log')
    xlabel(ax(3),'Measurement time (s)'), ylabel(ax(3),'Normalized innovation squared')
    j = find(r.aligned.extraSteps>0 & r.t<=2);
    stem(ax(5),r.t(j),r.aligned.extraSteps(j),'Color',c(4,:),'LineWidth',1.1,'MarkerSize',4)
    xlabel(ax(5),'Arrival time (s)'), ylabel(ax(5),'Extra 10 ms predictions')
    values = r.summary.rmsPositionCm([1 2 3 5 6]);
    barh(ax(6),values,'FaceColor','flat','CData',c([3 1 2 1 2],:))
    set(ax(6),'YDir','reverse','YTick',1:5,'YTickLabel',["Instant" "Arrival" "Replay" "Spikes" "Gated"])
    xlim(ax(6),[0 1.28*max(values)])
    text(ax(6),values,1:5,compose(" %.2f",values),'Color',c(3,:))
    xlabel(ax(6),'Position RMSE (cm)')
end
