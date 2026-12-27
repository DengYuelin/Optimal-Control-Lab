function [r,fig] = chapter1_17(visible)
    % CHAPTER1_17   A feasible local QP can miss the nonlinear corridor.
    % [r,fig] = chapter1_17('off'); disp(r.sqp.history)
    % The QP Hessian q.H is distinct from the number of control intervals.
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    p = lab.constrained.problem();
    r.p = p;
    linear = lab.constrained.problem(p.tseq(end),0);
    r.linear = lab.constrained.sqp(linear,p.Uref,1);
    r.once = lab.constrained.sqp(p,p.Uref,1);
    r.sqp = lab.constrained.sqp(p,p.Uref,15);
    r.al = lab.constrained.augmented(p,100,12);
    bad = p;
    bad.x0 = [0.33;1];
    r.unreachable = lab.constrained.sqp(bad,p.Uref,15);
    r.maxDifference = max(abs(r.al.U-r.sqp.U));
    method = ["Linear QP";"One nonlinear update";"SQP";"AL-iLQR"];
    runs = {r.linear,r.once,r.sqp,r.al};
    J = cellfun(@(a) a.J,runs)';
    violation = cellfun(@(a) a.violation,runs)';
    peak = cellfun(@(a) a.peak,runs)';
    r.summary = table(method,J,violation,peak);
    if nargout==0
        disp(r.summary)
        disp(r.sqp.history)
        fprintf('Stops: %s / %s / %s. SQP vs AL max command gap %.3g\n',...
            r.once.stop,r.sqp.stop,r.unreachable.stop,r.maxDifference)
    end

    [fig,ax,c] = lesson_figure(visible,"1.17   From one quadratic program to SQP",...
        ["A   Replay the first solution with drag" "B   Relinearize after each replay" ...
         "C   Two methods, one nonlinear problem" "D   A different start can rule out every action"]);
    lesson_lines(ax(1),p.tseq,[r.once.error;r.sqp.error;...
        r.once.first.localX(1,:)-p.Xref(1,:)],...
        ["First replay" "SQP" "First QP model"],"Lateral error (m)");
    yline(ax(1),[-1 1]*p.width,':','Color',c(3,:),'LineWidth',1.3)
    hist = r.sqp.history;
    plot(ax(2),1:height(hist),hist.positionGap,'-o','Color',c(1,:),'LineWidth',1.6)
    plot(ax(2),1:height(hist),hist.violation,'-o','Color',c(2,:),'LineWidth',1.6)
    set(ax(2),'YScale','log')
    xlabel(ax(2),'QP solves')
    ylabel(ax(2),'Distance (m)')
    legend(ax(2),["Prediction defect" "Corridor violation"],...
        'Location','southoutside','Orientation','horizontal','Box','off')
    h = lesson_lines(ax(3),p.tseq,[r.sqp.U;r.al.U],["SQP" "AL-iLQR"],"Command (m/s^2)");
    set(h(1),'LineStyle','-','LineWidth',2.6)
    set(h(2),'LineStyle','--')
    yline(ax(3),[-1 1]*p.limit,':','Color',c(3,:))
    plot(ax(4),r.unreachable.gate,[1 1],'-o','Color',c(2,:),'LineWidth',3.5)
    plot(ax(4),r.unreachable.reach,[2 2],'-o','Color',c(1,:),'LineWidth',3.5)
    set(ax(4),'YLim',[0.5 2.5],'YTick',[1 2],'YTickLabel',["Gate" "Reachable"])
    xline(ax(4),r.unreachable.gate(2),':','Color',c(3,:))
    xlabel(ax(4),'Lateral position after 0.1 s (m)')
end
