function [r,fig] = chapter2_20(visible,folder)
    % CHAPTER2_20   Search for failure, replay it, estimate risk independently.
    % r = chapter2_20(); disp(r.factors); lab.racing.replay_benchmark(r.pair)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = fullfile(fileparts(mfilename('fullpath')),'data','RCA2','acceptance'); end
    loadTable = @(id) readtable(fullfile(folder,id+".csv"),'TextType','string');
    r.lesson = 20;
    r.search = loadTable("search");
    r.boundary = loadTable("boundary");
    r.factors = loadTable("factors");
    r.regression = loadTable("regression");
    r.population = loadTable("population");
    r.mc = loadTable("montecarlo");
    b = r.boundary;
    assert(isequal(b.status,["finished";"contact"]) && b.mu(1)>b.mu(2))
    assert(isequal(b{1,["seed","delay","bias","servo"]},b{2,["seed","delay","bias","servo"]}))
    r.pair = lab.racing.acceptance_pair(folder,["case_pass" "case_hit"],...
        compose("μ = %.6f",b.mu'),b.status',"2.20");
    m = r.mc;
    assert(isequal(m(:,r.population.Properties.VariableNames),r.population),...
        'Monte Carlo outcomes must match the pre-drawn scenarios in order.')
    assert(numel(unique(m.seed))==height(m) && ~any(ismember(m.seed,r.search.seed)))
    assert(all(isnan(m.valid)==(m.status~="finished")))
    % The unconditional estimate is the sample proportion under the fixed
    % mixture, not the unweighted average of the three conditional rates.
    failed = m.status~="finished";
    counts = [height(m);accumarray(1+m.delay,1,[3 1])];
    failures = [sum(failed);accumarray(1+m.delay,double(failed),[3 1])];
    assert(all(counts>0))
    p = failures./counts;
    z = 1.95996398454;
    center = (p+z^2./(2*counts))./(1+z^2./counts);
    half = z*sqrt(p.*(1-p)./counts+z^2./(4*counts.^2))./(1+z^2./counts);
    cases = ["All";"0 ms";"40 ms";"80 ms"];
    r.summary = table(cases,counts,failures,p,max(0,center-half),min(1,center+half),...
        'VariableNames',{'delay','n','failures','rate','lower95','upper95'});
    if nargout==0
        disp(r.factors(:,["change","mu","delay","bias","status","seconds","valid"]))
        disp(r.summary)
    end

    [fig,ax,c] = lesson_figure(visible,"2.20   Finding a failure and estimating its frequency",...
        ["A   One branch of the adaptive search" "B   Same bend, same localization noise" ...
         "C   Independent draws from the fixed mixture" "D   Failure rate and 95% Wilson interval"]);
    a = r.search(r.search.delay==b.delay(1) & r.search.bias==b.bias(1),:);
    plot(ax(1),1:height(a),a.mu,'-','Color',[.70 .75 .8],'HandleVisibility','off')
    for i = 1:2
        hit = a.status==b.status(i);
        scatter(ax(1),find(hit),a.mu(hit),50,c(3-i,:),'filled')
        trial = r.pair.runs{i};
        plot(ax(2),trial.s,trial.ey,'LineWidth',1.6,'Color',c(3-i,:))
        hit = failed==(i==2);
        scatter(ax(3),m.mu(hit),100*m.bias(hit),20+26*m.delay(hit),c(3-i,:),'filled')
    end
    xlabel(ax(1),'Trial in branch'), ylabel(ax(1),'Friction coefficient')
    xticks(ax(1),1:height(a))
    xlabel(ax(2),'Station (m)'), ylabel(ax(2),'True lateral offset (m)')
    t = r.pair.runs{2};
    xlim(ax(2),[max(0,t.s(end)-5) t.s(end)+1])
    plot(ax(2),t.s(end),t.ey(end),'x','Color',c(1,:),'LineWidth',2,...
        'MarkerSize',10,'HandleVisibility','off')
    xlabel(ax(3),'Friction coefficient   (larger dot = longer delay)')
    ylabel(ax(3),'Localization bias (cm)')
    for k = [1 2 3]
        labels = ["Finished" "Failed"];
        if k==2, labels = r.pair.labels; end
        legend(ax(k),labels,'Location','southoutside','Orientation','horizontal','Box','off')
    end
    errorbar(ax(4),1:4,100*p,100*(p-r.summary.lower95),100*(r.summary.upper95-p),...
        'o','LineWidth',1.7,'Color',c(3,:),'MarkerFaceColor',c(2,:),'MarkerSize',7)
    yline(ax(4),100*p(1),':','Color',c(2,:))
    set(ax(4),'XTick',1:4,'XTickLabel',cases+" (n="+counts+")",'XLim',[.4 4.6],'YLim',[0 104])
    ylabel(ax(4),'Laps without a valid finish (%)'), xlabel(ax(4),'Additional delay')
end
