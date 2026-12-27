function [r,fig] = chapter1_19(visible)
    % CHAPTER1_19   One MPPI update per sample in the lesson 1.18 gust.
    % [r,fig] = chapter1_19('off'); disp(r.summary); disp(r.trials)
    % Column j of draw.noise perturbs the entire input sequence of candidate j.
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    r = lab.constrained.gust();
    p = r.p;
    r.sqp = lab.constrained.rolling(p,r.plan,"SQP",r.H,r.wind);
    r.budgets = [64 256 1024];
    r.seeds = 17:28;
    n = numel(r.seeds);
    b = numel(r.budgets);
    rows = zeros(n*b,7);
    for j = 1:b
        for i = 1:n
            a = lab.constrained.rolling(p,r.plan,"MPPI",r.H,r.wind,r.budgets(j),r.seeds(i));
            if i==1, r.examples(j) = a; end
            rows((j-1)*n+i,:) = [a.count a.seed a.J a.violation ...
                sum(a.numValid==0) mean(a.effective) median(a.feedback)];
        end
    end
    r.trials = array2table(rows,'VariableNames',...
        {'samples','seed','J','violation','emptyDraws','meanEffective','feedbackMs'});
    J = reshape(r.trials.J,n,b);
    v = reshape(r.trials.violation,n,b);
    ok = v<=1e-6;
    method = ["SQP";"MPPI "+string(r.budgets')];
    runs = [1;n*ones(b,1)];
    feasible = [double(r.sqp.violation<=1e-6);sum(ok)'];
    medianJ = [r.sqp.J;median(J)'];
    worstViolation = [r.sqp.violation;max(v)'];
    medianMs = [median(r.sqp.feedback);median(reshape(r.trials.feedbackMs,n,b))'];
    r.summary = table(method,runs,feasible,medianJ,worstViolation,medianMs);
    if nargout==0
        disp(r.summary)
        fprintf('Empty sample sets across %d steps per budget:\n',n*numel(p.Uref))
        disp(sum(reshape(r.trials.emptyDraws,n,b)))
    end

    [fig,ax,c] = lesson_figure(visible,"1.19   MPPI on the same windy flight",...
        ["A   One window after the gust begins" "B   Only feasible draws get weight" ...
         "C   Score and feasibility belong together" "D   Maximum violation in each flight"]);
    a = r.examples(end).snapshot;
    d = a.draw;
    ref = a.problem.Xref(1,:);
    t = a.t;
    fill(ax(1),[t fliplr(t)],[ref-p.width fliplr(ref+p.width)],...
        [0.86 0.92 0.95],'EdgeColor','none','HandleVisibility','off')
    h = plot(ax(1),t,d.Y(:,1:24:end),'Color',[0.60 0.68 0.72]);
    [~,best] = max(d.weights);
    top = plot(ax(1),t,d.Y(:,best),'--','Color',c(1,:),'LineWidth',2);
    out = plot(ax(1),t,a.trial.X(1,:),'Color',c(2,:),'LineWidth',1.9);
    xlabel(ax(1),'Time (s)')
    ylabel(ax(1),'Lateral position (m)')
    xlim(ax(1),t([1 end]))
    legend(ax(1),[h(1) top out],["Samples" "Top weight" "Update"],...
        'Location','southoutside','Orientation','horizontal','Box','off')
    scatter(ax(2),d.J(~d.valid),d.weights(~d.valid),12,c(1,:),'filled')
    scatter(ax(2),d.J(d.valid),d.weights(d.valid),20,c(2,:),'filled')
    xlabel(ax(2),'Predicted cost')
    ylabel(ax(2),'Weight')
    legend(ax(2),["Rejected" "Feasible"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')
    offsets = linspace(-0.22,0.22,n)';
    spots = offsets+(1:b);
    good = scatter(ax(3),spots(ok),J(ok),26,c(2,:),'filled');
    bad = scatter(ax(3),spots(~ok),J(~ok),36,c(1,:),'x','LineWidth',1.4);
    sqp = yline(ax(3),r.sqp.J,':','Color',c(3,:),'LineWidth',1.6);
    ylabel(ax(3),'Executed cost')
    legend(ax(3),[good bad sqp],["Feasible" "Violation" "SQP"],...
        'Location','southoutside','Orientation','horizontal','Box','off')
    scatter(ax(4),spots(:),1e3*v(:),26,c(1,:),'filled')
    ylabel(ax(4),'Peak violation (mm)')
    for i = 3:4
        set(ax(i),'XTick',1:b,'XTickLabel',string(r.budgets),'XLim',[0.5 b+0.5])
        xlabel(ax(i),'Draws per sample')
    end
end
