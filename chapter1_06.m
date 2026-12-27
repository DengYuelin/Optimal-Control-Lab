function [r,fig] = chapter1_06(visible,U)
    % CHAPTER1_06   Differentiate a whole swing with the later torques fixed.
    % [r,fig] = chapter1_06('off'); disp(r.summary)
    if nargin < 1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin < 2
        r = lab.examples.pendulum_gradient();
    else
        r = lab.examples.pendulum_gradient(U);
    end
    if nargout==0
        disp(r.summary)
        disp(r.kick([11 22 31],:))
    end

    [fig,ax,c] = lesson_figure(visible,"1.6   Change one torque and keep all later commands fixed",...
        ["A   The first torque changes the final angle" "B   What did the first slope predict?" ...
         "C   One backward pass, all 60 derivatives" "D   How small should the test step be?"]);
    test = r.kick;
    plot(ax(1),test.delta,test.endAngleChange,'Color',c(3,:),'LineWidth',1.8)
    xlabel(ax(1),'First torque change (N m)')
    ylabel(ax(1),'Final angle change (rad)')
    plot(ax(2),test.delta,test.actual,'Color',c(2,:),'LineWidth',1.8)
    plot(ax(2),test.delta,test.predicted,'--','Color',c(1,:),'LineWidth',1.5)
    xlabel(ax(2),'First torque change (N m)')
    ylabel(ax(2),'Change in cost')
    legend(ax(2),["Nonlinear rollout" "First order"],'Location','northeast','Box','off')

    t = r.problem.tseq(1:end-1);
    plot(ax(3),t,r.direct,':','Color',c(1,:),'LineWidth',1.8)
    plot(ax(3),t,r.gradient,'Color',c(3,:),'LineWidth',1.7)
    plot(ax(3),t,r.central,'o','Color',c(2,:),'MarkerSize',4,'LineWidth',1.1)
    xlabel(ax(3),'Command time (s)')
    ylabel(ax(3),'Cost derivative per N m')
    legend(ax(3),["Direct only" "Adjoint" "Central difference"],...
        'Location','southoutside','Orientation','horizontal','Box','off','FontSize',9)
    plot(ax(4),r.sweep.step,r.sweep.maxError,'-o','Color',c(2,:),...
        'MarkerFaceColor',c(2,:),'LineWidth',1.6,'MarkerSize',5)
    set(ax(4),'XScale','log','YScale','log')
    ylim(ax(4),'padded')
    xlabel(ax(4),'Central difference step (N m)')
    ylabel(ax(4),'Max. absolute gradient error')
end
