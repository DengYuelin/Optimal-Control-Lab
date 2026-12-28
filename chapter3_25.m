function [r,fig] = chapter3_25(visible)
    % CHAPTER3_25   Paired lap trials and a time-aligned passing decision.
    % r = chapter3_25(false); disp(r.summary); disp(r.traffic); disp(r.timeline)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    r.lesson = 25;
    % Rows 1:4 and 5:8 use the same four maps and pose settings.
    biasM = [repmat([0;.08],4,1);0;0];
    warpM = [0;0;.45;.45;0;0;.45;.45;0;0];
    cap = [3.4*ones(4,1);2.4*ones(4,1);3.4;2.4];
    delay = [zeros(8,1);1;1];
    status = strings(10,1);
    data = nan(10,6);
    r.laps = cell(10,1);
    for i = 1:10
        a = lab.racing.diagnose_lap(biasM(i),warpM(i),cap(i),delay(i));
        r.laps{i} = a;
        status(i) = a.status;
        data(i,:) = [a.lapS a.t(end) a.lengthM a.seenCm a.rmsCm a.gapM];
    end
    r.summary = [table(biasM,warpM,cap,delay,status) array2table(data,'VariableNames',...
        {'lapS','endS','lengthM','seenCm','rmsCm','gapM'})];
    % Each contrast changes one interface only. NaN propagates if a lap fails.
    base = [1;1;1;1;5;8;8;8];
    trial = [2;3;5;9;10;7;6;4];
    effect = ["pose";"map";"cap";"queue";"queue";"fixPose";"fixMap";"liftCap"];
    deltaS = r.summary.lapS(trial)-r.summary.lapS(base);
    deltaCm = r.summary.rmsCm(trial)-r.summary.rmsCm(base);
    deltaCm(~isfinite(deltaS)) = NaN;
    r.effects = table(base,trial,effect,deltaS,deltaCm);
    [r.runs,r.traffic,r.timeline] = lab.racing.diagnose_traffic();
    if nargout==0
        disp(r.summary), disp(r.effects), disp(r.traffic), disp(r.timeline)
    end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    fig = draw(r,visible);
end

function fig = draw(r,visible)
    [fig,ax,c] = lesson_figure(visible,"3.25   Change one input, then compare on the same clock",...
        ["A   Empty-track laps" "B   Tracking at 2.4 m/s" "C   With one queued tick" ...
         "D   Progress in six seconds" "E   Forecast made 0.48 s earlier" "F   When did braking start?"]);
    cases = ["Clean" "Pose" "Map" "Both"];
    s = r.summary;
    for i = 1:2
        plot(ax(1),1:4,s.lapS((1:4)+4*(i-1)),'-o','LineWidth',1.6)
        a = r.laps{8+i};
        plot(ax(3),a.t,a.wall,'LineWidth',1.6,'Color',c(i,:))
        if a.status=="contact"
            plot(ax(3),a.t(end),a.wall(end),'x','MarkerSize',10,'LineWidth',2,...
                'Color',c(i,:),'HandleVisibility','off')
        end
    end
    set(ax(1),'XTick',1:4,'XTickLabel',cases,'XLim',[.7 4.3])
    ylabel(ax(1),'Lap time (s)')
    legend(ax(1),["3.4 m/s" "2.4 m/s"])
    bars = bar(ax(2),[s.seenCm(5:8) s.rmsCm(5:8)]);
    for i = 1:2, bars(i).FaceColor = c(i,:); end
    set(ax(2),'XTick',1:4,'XTickLabel',cases)
    ylabel(ax(2),'Lateral RMS error (cm)')
    legend(ax(2),["Measured" "Actual"])
    xlim(ax(3),[0 9]), ylim(ax(3),[-.05 .55])
    xlabel(ax(3),'Time (s)'), ylabel(ax(3),'Wall clearance (m)')
    legend(ax(3),["3.4 m/s" "2.4 m/s"])
    bars = bar(ax(4),reshape(r.traffic.progressM,2,[])');
    for i = 1:2, bars(i).FaceColor = c(i,:); end
    set(ax(4),'XTick',1:2,'XTickLabel',["Hold line" "Cut in"])
    ylabel(ax(4),'Progress (m)')
    legend(ax(4),["Follow only" "Pass allowed"])
    t = r.timeline;
    plot(ax(5),t.predS,t.forecastM,'-o','LineWidth',1.6)
    plot(ax(5),t.predS,t.truthM,'-o','LineWidth',1.6)
    xlabel(ax(5),'Forecast target time (s)'), ylabel(ax(5),'Leader offset (m)')
    legend(ax(5),["Predicted" "Actual"])
    stairs(ax(6),t.t,t.acc,'LineWidth',1.6)
    stairs(ax(6),t.t,t.appliedAcc,'--','LineWidth',1.6)
    plot(ax(6),t.t(end),t.appliedAcc(end),'o','Color',c(2,:),'HandleVisibility','off')
    ylim(ax(6),[-6.5 .5])
    xlabel(ax(6),'Control time (s)'), ylabel(ax(6),'Acceleration (m/s^2)')
    legend(ax(6),["Requested" "Applied"])
    for i = 1:6
        set(ax(i).Legend,'Location','southoutside','Orientation','horizontal','Box','off')
    end
end
