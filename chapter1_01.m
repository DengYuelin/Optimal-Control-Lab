function [r,fig] = chapter1_01(visible)
    % CHAPTER1_01   Stop a cart. What changes when time runs out?
    % [r,fig] = chapter1_01('off'); disp(r.deadline.scores)
    if nargin < 1, visible = get(groot,'DefaultFigureVisible'); end
    [cases,d] = lab.examples.double_integrator();
    obj = d.plant;
    regulation = cases([cases.name]=="regulation");
    r.regulation = cart_trial(regulation);

    %% Keep the same external score. Change only how the policy is designed.
    weights = regulation;
    weights.name = "weights";
    p = weights.problem;
    d.effortR = 16*p.R;
    Kgentle = lab.control.discrete_lqr(obj.A,obj.B,p.Q,d.effortR);
    weights.policies = [lab.feedback("Position only",[d.K(1) 0]),...
        lab.feedback("LQR",d.K),lab.feedback("Higher R",Kgentle)];
    r.weights = cart_trial(weights);

    %% Keep Q, R, Qf and the initial state. Double the time available.
    short = cases([cases.name]=="deadline");
    r.deadline = cart_trial(short);
    p = short.problem;
    H = 2*size(p.Uref,2);
    longer = short;
    longer.name = "longer";
    longer.problem = lab.problem_setup(obj,p.x0,H,p.Q,p.R,p.Qf);
    [d.Klong,d.Plong] = lab.control.finite_lqr(obj.A,obj.B,p.Q,p.R,p.Qf,H);
    longer.policies(2).K = d.Klong;
    r.longer = cart_trial(longer);
    r.design = d;

    % Compare costs within each deadline. A small position is not a stop.
    cols = {'policy','J','endOffset','endVelocity','peakForce'};
    a = r.deadline.scores(:,cols);
    b = r.longer.scores(:,cols);
    a.time = repmat(p.tseq(end),height(a),1);
    b.time = repmat(longer.problem.tseq(end),height(b),1);
    r.summary = movevars([a;b],'time','Before',1);
    if nargout==0
        disp(r.weights.scores(:,{'policy','positionRMSE','peakForce'}))
        disp(r.summary)
    end

    [fig,ax,color] = lesson_figure(visible,"1.1   Stopping a cart under a deadline",...
        ["A   What does the feedback penalize?" "B   Same terminal weights, two deadlines" ...
         "C   How far from the target?" "D   Is the cart at rest?"]);
    x = r.weights.runs;
    lesson_lines(ax(1),weights.problem.tseq,[x(1).X(1,:); x(2).X(1,:); x(3).X(1,:)],...
        [x.name],"Position (m)");
    t = p.tseq;
    tl = longer.problem.tseq;
    stairs(ax(2),tl,[reshape(d.Klong(1,1,:),1,[]) d.Klong(1,1,end)],...
        'Color',color(3,:),'LineWidth',1.8)
    stairs(ax(2),t,[reshape(d.Kshort(1,1,:),1,[]) d.Kshort(1,1,end)],...
        'Color',color(2,:),'LineWidth',1.8)
    yline(ax(2),d.K(1),'--','Color',color(1,:),'LineWidth',1.5)
    xlim(ax(2),tl([1 end]))
    xlabel(ax(2),'Time (s)')
    ylabel(ax(2),'Position gain (N/m)')
    legend(ax(2),[compose("%.2g s",[tl(end) t(end)]) "Stationary"],...
        'Location','southoutside','Orientation','horizontal','Box','off','FontSize',9)
    x = r.deadline.runs;
    lesson_lines(ax(3),t,[x(1).X(1,:);x(2).X(1,:)],[x.name],"Position (m)");
    lesson_lines(ax(4),t,[x(1).X(2,:);x(2).X(2,:)],[x.name],"Velocity (m/s)");
    ylim(ax(3),[0 1.05])
    for i = 1:2
        plot(ax(2+i),t(end),[x(1).X(i,end) x(2).X(i,end)],'o',...
            'Color',color(3,:),'LineWidth',1.2,'Clipping','off')
    end
end
