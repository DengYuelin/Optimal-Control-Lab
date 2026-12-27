function [r,fig] = chapter1_07(visible)
    % CHAPTER1_07   Optimize a swing, starting with sixty zero torques.
    % [r,fig] = chapter1_07('off'); lab.examples.replay_pendulum(r)
    if nargin < 1, visible = get(groot,'DefaultFigureVisible'); end
    r = lab.examples.pendulum_planning();
    p = r.problem;
    t = p.tseq;
    U0 = zeros(size(p.Uref));
    r.summary = r.scores;

    %% Both methods take the same first step. Compare the next directions.
    a = lab.control.trajectory(p,U0,"iLQR",1);
    b = lab.control.trajectory(p,U0,"DDP",1);
    r.first = struct('iLQR',a,'DDP',b,'commandGap',max(abs(a.U-b.U)),...
        'nextDirectionGap',max(abs(a.kseq-b.kseq),[],'all'));
    r.replay = struct('t',t,'theta',[a.X(1,:);r.iLQR.X(1,:);r.DDP.X(1,:)],...
        'labels',["First update" "iLQR" "DDP"]);

    %% Reconstruct the first DDP backtrack. Freeze the same nominal trajectory.
    idx = find(r.DDP.info.alpha<1,1);
    if isempty(idx), idx = 1; end
    base = lab.control.trajectory(p,U0,"DDP",idx-1);
    r.base = base;
    alpha = [0; 2.^(-5:0)'];
    J = zeros(size(alpha));
    noFeedback = zeros(size(alpha));
    for i = 1:numel(alpha)
        J(i) = trial(p,base,base.Kseq,alpha(i));
        noFeedback(i) = trial(p,base,zeros(size(base.Kseq)),alpha(i));
    end
    r.search = table(alpha,J,noFeedback);
    r.update = idx;
    r.acceptedAlpha = r.DDP.info.alpha(idx);
    if nargout==0
        disp(r.summary)
        fprintf('DDP update %d, accepted alpha = %.4f\n',idx,r.acceptedAlpha)
        disp(r.search)
    end

    [fig,ax,c] = lesson_figure(visible,"1.7   Finding a swing from a target alone",...
        ["A   Cost after accepted updates" "B   Scale only the feedforward correction" ...
         "C   From the first update to a swing" "D   What did the solver ask of the motor?"]);
    plans = [r.iLQR,r.DDP];
    for i = 1:2
        info = plans(i).info;
        plot(ax(1),0:numel(info.alpha),info.cost,'-o','Color',c(i,:),...
            'MarkerSize',4,'LineWidth',1.6)
    end
    xlabel(ax(1),'Accepted updates')
    ylabel(ax(1),'Nonlinear cost')
    legend(ax(1),["iLQR" "DDP"],'Location','northeast','Box','off')
    plot(ax(2),alpha,noFeedback,'--o','Color',c(1,:),'LineWidth',1.5,'MarkerSize',4)
    plot(ax(2),alpha,J,'-o','Color',c(2,:),'LineWidth',1.6,'MarkerSize',4)
    yline(ax(2),base.J,':','Color',c(3,:),'LineWidth',1.5)
    plot(ax(2),r.acceptedAlpha,r.DDP.info.cost(idx+1),'o',...
        'Color',c(3,:),'MarkerFaceColor',c(3,:),'MarkerSize',7)
    xlabel(ax(2),sprintf('Trial step at DDP update %d',idx))
    ylabel(ax(2),'Nonlinear cost')
    legend(ax(2),["Open loop" "With feedback" "Before" "Accepted"],'Location',...
        'southoutside','Orientation','horizontal','Box','off','FontSize',9)
    h = lesson_lines(ax(3),t,r.replay.theta,r.replay.labels,"Angle (rad)");
    set(h(3),'LineStyle','none','Marker','o','MarkerIndices',1:4:numel(t),'MarkerSize',4)
    yline(ax(3),pi,':','Upright','LabelHorizontalAlignment','left')
    h = lesson_lines(ax(4),t,[r.iLQR.U;r.DDP.U],["iLQR" "DDP"],"Torque (N m)");
    set(h(1),'LineStyle','-','LineWidth',2.5)
    set(h(2),'LineStyle','--','LineWidth',1.6)
end

function value = trial(p,base,K,alpha)
    [X,U] = lab.control.trajectory_step(p,base.X,base.U,base.kseq,K,alpha);
    value = lab.getCost(X,U,p);
end
