function [r,fig] = chapter1_16(visible)
    % CHAPTER1_16   Which part of the controller sees the corridor?
    % [r,fig] = chapter1_16('off'); disp(r.al.history)
    % X(:,k) holds lateral position (m) and velocity (m/s). U(k) is in m/s^2.
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    p = lab.constrained.problem();
    r.p = p;
    v = p.Xref(2,1:end-1);
    r.request = diff(p.Xref(2,:))/p.dt+p.drag*v.*abs(v);
    r.clipped = lab.constrained.rollout(p,min(p.limit,max(-p.limit,r.request)));
    r.box = lab.constrained.augmented(p,0,1);
    r.al = lab.constrained.augmented(p,100,12);
    % At each rho, restart from zero without multiplier updates.
    penalties = r.al.history.rho;
    for i = 1:numel(penalties)
        r.penalty(i) = lab.constrained.augmented(p,penalties(i),1);
    end
    runs = {r.clipped,r.box,r.penalty(1),r.penalty(end),r.al};
    method = ["Clip feedforward";"Box iLQR";"Fixed penalty";"High penalty";"AL-iLQR"];
    J = cellfun(@(a) a.J,runs)';
    peak = cellfun(@(a) a.peak,runs)';
    violation = cellfun(@(a) a.violation,runs)';
    feasible = violation<=1e-6 & peak<=p.limit+1e-8;
    r.summary = table(method,J,peak,violation,feasible);
    if nargout==0
        disp(r.summary)
        disp(r.al.history)
    end

    [fig,ax,c] = lesson_figure(visible,"1.16   When an input limit cannot keep you in the corridor",...
        ["A   Fix x and z, optimize y" "B   Same input bound, different tracking errors" ...
         "C   At the same penalty coefficient" "D   Where do the walls matter?"]);
    x = p.xyz(1,:);
    y = p.Xref(1,:);
    fill(ax(1),[x fliplr(x)],[y-p.width fliplr(y+p.width)],...
        [0.86 0.92 0.95],'EdgeColor','none')
    plot(ax(1),x,r.clipped.X(1,:),'--','Color',c(1,:),'LineWidth',1.6)
    plot(ax(1),x,r.al.X(1,:),'-','Color',c(2,:),'LineWidth',1.8)
    xlabel(ax(1),'Prescribed x (m)')
    ylabel(ax(1),'Lateral position (m)')
    legend(ax(1),["Corridor" "Clipped reference" "AL-iLQR"],...
        'Location','southoutside','Orientation','horizontal','Box','off')
    lesson_lines(ax(2),p.tseq,[r.box.error;r.al.error;r.penalty(1).error],...
        ["Box iLQR" "AL-iLQR" "Fixed penalty"],"Lateral error (m)");
    yline(ax(2),[-1 1]*p.width,':','Color',c(3,:),'LineWidth',1.3)
    plot(ax(3),penalties,[r.penalty.violation],'-o','Color',c(1,:),'LineWidth',1.6)
    plot(ax(3),penalties,r.al.history.violation,'-o','Color',c(2,:),'LineWidth',1.6)
    set(ax(3),'XScale','log','YScale','log','YMinorGrid','off')
    yline(ax(3),1e-6,':','Tolerance','LabelHorizontalAlignment','left')
    xlabel(ax(3),'Penalty coefficient')
    ylabel(ax(3),'Peak violation (m)')
    legend(ax(3),["Independent penalties" "AL outer loop"],...
        'Location','southoutside','Orientation','horizontal','Box','off')
    stem(ax(4),p.tseq,r.al.lambda(1,:),'filled','Color',c(1,:),'MarkerSize',4)
    stem(ax(4),p.tseq,-r.al.lambda(2,:),'filled','Color',c(2,:),'MarkerSize',4)
    xlabel(ax(4),'Time (s)')
    ylabel(ax(4),'Signed multiplier')
    legend(ax(4),["Upper" "Lower (negated)"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')
end
