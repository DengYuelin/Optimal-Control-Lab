function [r,fig] = chapter1_18(visible)
    % CHAPTER1_18   Split preparation and feedback, then take one SQP step.
    % [r,fig] = chapter1_18('off'); disp(r.summary)
    % At h = 0.1 s, X(:,14) is the first state affected by the gust (t = 1.3 s).
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    r = lab.constrained.gust();
    p = r.p;
    r.open = lab.constrained.rollout(p,r.plan.U,r.wind);
    run = @(name) lab.constrained.rolling(p,r.plan,name,r.H,r.wind);
    r.sqp = run("SQP");
    r.rti = run("RTI");
    cases = [r.sqp r.rti];
    method = [cases.method]';
    J = [cases.J]';
    violation = [cases.violation]';
    meanQP = arrayfun(@(s) mean(s.passes),cases)';
    maxForecast = arrayfun(@(s) max(s.predictedViolation),cases)';
    prepMs = arrayfun(@(s) median(s.prep),cases)';
    feedbackMs = arrayfun(@(s) median(s.feedback),cases)';
    maxFeedbackMs = arrayfun(@(s) max(s.feedback),cases)';
    r.summary = table(method,J,violation,maxForecast,meanQP,prepMs,feedbackMs,maxFeedbackMs);
    if nargout==0
        disp(r.summary)
        fprintf('Open-loop peak violation %.4f m\n',r.open.violation)
    end

    [fig,ax,c] = lesson_figure(visible,"1.18   What can be computed before a gust is measured?",...
        ["A   A gust between 1.2 and 1.5 s" "B   Change in the command after one QP" ...
         "C   Online QP solves per sample" "D   Replay the nonlinear forecast"]);
    t = p.tseq;
    lesson_lines(ax(1),t,[r.open.error;r.sqp.error;r.rti.error],...
        ["Open loop" "Full SQP" "RTI"],"Lateral error (m)");
    yline(ax(1),[-1 1]*p.width,':','Color',c(3,:),'LineWidth',1.3)
    stairs(ax(2),t,[r.rti.U-r.sqp.U r.rti.U(end)-r.sqp.U(end)],'LineWidth',1.55)
    xlabel(ax(2),'Time (s)')
    ylabel(ax(2),'RTI minus SQP (m/s^2)')
    lesson_lines(ax(3),t,[r.sqp.passes;r.rti.passes],...
        ["Full SQP" "RTI"],"Number of QPs");
    ylim(ax(3),[0 max(r.sqp.passes)+1])
    realized = max(0,abs(r.rti.error(2:end))-p.width);
    lesson_lines(ax(4),t,1e3*[r.rti.predictedViolation;realized],...
        ["Worst in RTI window" "Actual next sample"],"Violation (mm)");
    for i = 1:4
        xlim(ax(i),t([1 end]))
        xregion(ax(i),1.2,1.5,'FaceAlpha',0.1,'HandleVisibility','off')
    end
end
