function [r,fig] = chapter1_23(visible,seed)
    % CHAPTER1_23   Learn an action distribution and evaluate its return.
    % [r,fig] = chapter1_23('off',23); disp(r.summary)
    % The actor stores theta as a row. The gains in r.summary use the sign convention K = -theta.
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, seed = 23; end
    r = lab.examples.cart_sac(seed);
    if nargout==0
        disp(r.summary)
        fprintf('Action entropy in nats: %.3f and %.3f\n',r.learned.entropy)
        disp(r.probe([26 49],:))
    end

    [fig,ax,c] = lesson_figure(visible,"1.23   Learn the force or evaluate a proposed force?",...
        ["A   Train on cart transitions" "B   Which first force is best?" ...
         "C   Two policies at the same starting point" "D   One test with matched random draws"]);
    a = r.learned(1);
    h = a.history;
    plot(ax(1),1:size(h,1),h(:,1:2),'LineWidth',1.7)
    yline(ax(1),r.Kdiscount(1),'--','Color',c(3,:),'LineWidth',1.2)
    yline(ax(1),r.Kdiscount(2),'--','Color',c(3,:),'LineWidth',1.2)
    xlabel(ax(1),'Actor updates')
    ylabel(ax(1),'Gain (N/m or N s/m)')
    legend(ax(1),["Position" "Velocity" "Discounted LQR"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')
    q = r.probe;
    score = [q.reward q.critic q.rollout];
    gap = score-max(score,[],1);
    plot(ax(2),q.force,gap(:,1:2),'LineWidth',1.7)
    plot(ax(2),q.force(1:4:end),gap(1:4:end,3),'o','Color',c(3,:),'LineWidth',1.25)
    xlabel(ax(2),'First force (N)')
    ylabel(ax(2),'Score relative to own maximum')
    legend(ax(2),["Immediate" "Critic" "Rollouts"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')

    u = -10:0.01:-1.5;
    for i = 1:2
        actor = r.learned(i);
        sigma = actor.sigma;
        density = exp(-0.5*((u-actor.theta*r.x0)/sigma).^2)/(sqrt(2*pi)*sigma);
        plot(ax(3),u,density,'LineWidth',1.7)
    end
    xlabel(ax(3),'First force (N)')
    ylabel(ax(3),'Probability density (1/N)')
    key = compose("\\alpha = %.2f",r.alpha);
    legend(ax(3),key,'Location','southoutside','Orientation','horizontal','Box','off')
    b = r.runs;
    p = 1000*[b(5).X(1,:);b(6).X(1,:);b(3).X(1,:)];
    lesson_lines(ax(4),r.t,p,[key "Cool mean"],"Position (mm)");
    xlim(ax(4),[1.5 4])
    peak = max(abs(p(:,r.t>=1.5)),[],'all');
    ylim(ax(4),1.08*[-peak peak])
end
