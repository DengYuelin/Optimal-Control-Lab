function [r,fig] = chapter1_22(visible)
    % CHAPTER1_22   Learn one-step dynamics or the value beyond a horizon?
    % [r,fig] = chapter1_22(); disp(r.summary); disp(r.checks)
    % r.memory.V(j) is the remaining cost from X(:,j), with V(end) = 0.
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    c = lab.flight.mission();
    c.advance = 3;
    first = lab.flight.run(c);
    [m,gp] = lab.flight.remember(first,c);
    % Four main runs, plus two diagnostic runs with memory states only.
    % None of the six may update the data seen by a later run.
    c.H = 7;
    terminal = repelem(["Path grid";"History + progress";"History + value"],2);
    useGP = repmat([false;true],3,1);
    J = nan(6,1);
    for i = 1:6
        cfg = c;
        if i>=3, cfg.history = m; end
        if i>=5, cfg.mode = "memory"; end
        if useGP(i), cfg.gp = gp; end
        a = lab.flight.run(cfg);
        runs(i) = a; %#ok<AGROW>
        if a.valid
            evaluated = lab.flight.remember(a,c);
            J(i) = evaluated.V(1);
        end
    end
    summary = table(terminal,useGP,[runs.duration]',[runs.peak]',[runs.empty]',...
        [runs.valid]',J,'VariableNames',{'terminal','useGP','seconds','maxDistance',...
        'emptySets','valid','J'});
    % Revalidate the recorded continuations without retraining or feedback.
    same = lab.flight.recheck(first.X,first.U,c);
    changed = c;
    changed.wind = -1;
    shifted = lab.flight.recheck(first.X,first.U,changed);
    checks = table([c.wind;changed.wind],[nnz(same.valid);nnz(shifted.valid)],...
        [max(same.stepDefect);max(shifted.stepDefect)],...
        'VariableNames',{'wind','usableSuffixes','maxStepDefect'});
    grid = linspace(0,6,201);
    trueWind = lab.flight.disturbance(grid,c.wind);
    estimated = lab.flight.estimate(grid,gp);
    r = struct('first',first,'memory',m,'gp',gp,'settings',c,...
        'runs',runs,'summary',summary,'checks',checks,'same',same,'shifted',shifted,...
        'grid',grid,'trueWind',trueWind,'estimated',estimated);
    if nargout==0, disp(summary); disp(checks); end

    [fig,ax,clr] = lesson_figure(visible,"1.22   One successful flight, two kinds of information",...
        ["A   GP learns the missing acceleration" "B   How much cost remains?" ...
         "C   Same task, six frozen controllers" "D   Replay each recorded continuation"]);
    plot(ax(1),grid,trueWind(1,:),'LineWidth',2)
    plot(ax(1),grid,estimated(1,:),'--','LineWidth',1.8)
    plot(ax(1),grid,-trueWind(1,:),':','LineWidth',1.8)
    xlabel(ax(1),'World x (m)'), ylabel(ax(1),'Wind along x (m/s^2)')
    plot(ax(2),m.s,m.V,'LineWidth',1.7)
    plot(ax(2),m.s,first.duration-first.t,'--','LineWidth',1.7)
    id = unique([runs(6).plans.source]);
    id = id(id>0);
    plot(ax(2),m.s(id),m.V(id),'o','MarkerSize',4,'Color',clr(3,:))
    xlabel(ax(2),'Recorded progress'), ylabel(ax(2),'Cost or remaining seconds')
    bar(ax(3),reshape(J,2,[])','EdgeColor','none')
    yline(ax(3),m.V(1),':','LineWidth',1.5)
    set(ax(3),'XTick',1:3,'XTickLabel',["Path grid" "States only" "States + value"])
    ylabel(ax(3),'Executed cost J')
    plot(ax(4),m.s(1:end-1),same.peak,'LineWidth',1.7)
    plot(ax(4),m.s(1:end-1),shifted.peak,'LineWidth',1.7)
    yline(ax(4),c.radius,':','LineWidth',1.5)
    xlabel(ax(4),'Progress at start of replay'), ylabel(ax(4),'Max distance to curve (m)')
    labels = {["Original" "GP mean" "Reversed"],["Cost" "Time" "Chosen samples"],...
        ["No GP" "GP" "First flight"],["Original" "Reversed" "Radius"]};
    for i = 1:4
        legend(ax(i),labels{i},'Location','southoutside','Orientation','horizontal',...
            'Box','off','FontSize',9)
    end
end
