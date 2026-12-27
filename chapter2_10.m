function [r,fig] = chapter2_10(visible,folder)
    % CHAPTER2_10   SQP, one RTI step or MPPI in the same INI harness.
    % [r,fig] = chapter2_10(); lab.racing.replay_benchmark(r.pair)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = ""; end
    r = lab.racing.solvers(folder,["sqp0_2901" "mppi1024_2901"],["SQP" "MPPI 1024"]);
    r.lesson = 10;
    r.pair.lesson = "2."+r.lesson;
    t = r.trials(r.trials.seed>=2901,:);
    group = ["SQP";"RTI";"MPPI 64";"MPPI 256";"MPPI 1024"];
    t.method = upper(t.mode);
    select = t.samples>0;
    t.method(select) = "MPPI "+t.samples(select);
    data = zeros(5,10);
    for j=1:5
        b = t(t.method==group(j),:);
        assert(isequal(sort(b.seed),(2901:2903)'),'Expected three matched seeds.')
        ok = b.status=="finished";
        data(j,:) = [sum(ok),sum(b.contact),mean(b.seconds(ok)),mean(b.rmsCm(ok)),...
            mean(b.p95),mean(b.p99),max(b.worst),sum(b.late),100*sum(b.late)/sum(b.steps),sum(b.rejects)];
    end
    r.matched = t;
    r.summary = [table(group),array2table(data,'VariableNames',{'finished','contacts','seconds',...
        'rmsCm','meanP95us','meanP99us','worstUs','late','latePct','rejects'})];
    if nargout==0, disp(r.summary); end
    [fig,ax,c] = lesson_figure(visible,"2.10   Same 16-step model, same 40 ms budget",...
        ["A   Error at a shared station" "B   Why also check travel time?" ...
         "C   Tail time across three seeds" "D   One mark per completed run"]);
    for j=1:2
        b = r.pair.runs{j};
        plot(ax(1),b.s,100*b.ey,'LineWidth',1.55)
        plot(ax(2),b.s,b.v,'LineWidth',1.55)
    end
    for j=1:2
        xlim(ax(j),[28 44])
        xlabel(ax(j),'Station (m), seed 2901')
        legend(ax(j),r.pair.labels,'Location','southoutside','Orientation','horizontal','Box','off')
    end
    ylabel(ax(1),'Lateral error (cm)'), ylabel(ax(2),'Speed (m/s)')
    bar(ax(3),data(:,5:6)/1000,'EdgeColor','none')
    yline(ax(3),40,':','40 ms','HandleVisibility','off')
    set(ax(3),'YScale','log','YLim',[.05 80])
    ylabel(ax(3),'Mean per-run percentile (ms)')
    legend(ax(3),["P95" "P99"],'Location','southoutside','Orientation','horizontal','Box','off')
    for j=1:5
        b = t(t.method==group(j),:);
        plot(ax(4),j+[-.1;0;.1],b.rmsCm,'o','MarkerSize',6,'Color',c(2,:))
    end
    plot(ax(4),1:5,data(:,4),'d','MarkerFaceColor',c(1,:),'Color',c(1,:))
    ylabel(ax(4),'Lateral RMS (cm)')
    for j=3:4
        set(ax(j),'XTick',1:5,'XTickLabel',["SQP" "RTI" "64" "256" "1024"],'XLim',[.5 5.5])
        xlabel(ax(j),'Solver or MPPI sample count')
    end
end
