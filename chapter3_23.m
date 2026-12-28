function [r,fig] = chapter3_23(visible)
    % CHAPTER3_23   Time headway, queued commands and a braking reserve.
    % r = chapter3_23(false); disp(r.summary); disp(r.runs{8}.ticks)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    r.lesson = 23;
    scene = ["steady" "slow" "stop" "hard" "hard" "hard"];
    delay = [2 2 2 2 0 5];
    mode = ["fixed" "guard"];
    n = 2*numel(scene);
    r.runs = cell(n,1);
    rows = cell(n,1);
    for j = 1:n
        i = ceil(j/2);
        rule = mode(2-mod(j,2));
        a = lab.racing.traffic_run(scene(i),rule,delay(i));
        r.runs{j} = a;
        u = a.ticks;
        rows{j} = table(scene(i),rule,delay(i),a.status,firstBrake(u.t,u.acc),...
            firstBrake(u.t,u.appliedAcc),sum(u.forcedBrake),u.reserve(1),min(u.reserve),min(a.gap),...
            a.X(end,4),a.t(end),'VariableNames',{'scene','rule','delay','result',...
            'sentS','appliedS','brakeTicks','initialM','reserveM','gapM','endV','endS'});
    end
    r.summary = vertcat(rows{:});
    fig = [];
    if nargout==0, disp(r.summary); end
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    fig = draw(r,visible);
end

function t = firstBrake(time,a)
    % Ignore near-zero corrections to the cruising speed.
    i = find(a<-.1,1);
    if isempty(i), t = NaN; else, t = time(i); end
end

function fig = draw(r,visible)
    [fig,ax,c] = lesson_figure(visible,"3.23   Following a moving target with delayed braking",...
        ["A   Same initial clearance" "B   Leader brakes at 1.20 s" "C   Hard stop at 2.50 s" ...
         "D   Hard stop: clearance" "E   Estimated braking reserve" "F   Hard stop: first decision"]);
    names = ["Fixed gap" "Headway + guard"];
    for i = 1:2
        a = r.runs{2*i};
        plot(ax(1),a.t,a.gap,'Color',c(i+2,:),'LineWidth',1.7)
        b = r.runs{4+i};
        plot(ax(2),b.t,b.X(:,4),'Color',c(i,:),'LineWidth',1.6)
        d = r.runs{6+i};
        plot(ax(3),d.t,d.X(:,4),'Color',c(i,:),'LineWidth',1.6)
        plot(ax(4),d.t,d.gap,'Color',c(i,:),'LineWidth',1.6)
        stairs(ax(5),d.ticks.t,d.ticks.reserve,'Color',c(i,:),'LineWidth',1.4)
        if d.status=="contact"
            for j = 3:4
                y = d.X(end,4);
                if j==4, y = d.gap(end); end
                plot(ax(j),d.t(end),y,'x','Color',c(i,:),'MarkerSize',10,...
                    'LineWidth',2,'HandleVisibility','off')
            end
        end
    end
    plot(ax(2),b.t,b.leader(:,4),'--','Color',c(3,:),'LineWidth',1.4)
    plot(ax(3),d.t,d.leader(:,4),'--','Color',c(3,:),'LineWidth',1.4)
    for j = 1:5
        xlim(ax(j),[0 6]), xlabel(ax(j),'Time (s)')
        if j==1
            legend(ax(j),["Lead 2.4 m/s" "Lead 1.2 m/s"],'Box','off','Location','southoutside','Orientation','horizontal')
        elseif j<=3
            legend(ax(j),[names "Lead"],'Box','off','Location','southoutside','Orientation','horizontal')
        else
            yline(ax(j),0,':','Color',c(3,:),'HandleVisibility','off')
            legend(ax(j),names,'Box','off','Location','southoutside','Orientation','horizontal')
        end
    end
    ylabel(ax(1),'True clearance (m)')
    ylabel(ax(2),'Speed (m/s)')
    ylabel(ax(3),'Speed (m/s)')
    ylabel(ax(4),'True clearance (m)')
    ylabel(ax(5),'Reserve (m)')
    cases = 8:2:12;
    [selected,order] = sortrows(r.summary(cases,:),"delay");
    queued = cellfun(@(a) a.ticks.queuedM(1),r.runs(cases(order)));
    bars = bar(ax(6),100*[queued(:) selected.initialM]);
    bars(1).FaceColor = c(3,:);
    bars(2).FaceColor = c(2,:);
    set(ax(6),'XTick',1:3,'XTickLabel',string(40*selected.delay))
    xlabel(ax(6),'Command queue (ms)'), ylabel(ax(6),'Distance (cm)')
    legend(ax(6),["Travel in queue" "Reserve"],'Box','off','Location','southoutside','Orientation','horizontal')
end
