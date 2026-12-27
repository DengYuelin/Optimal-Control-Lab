function [r,fig] = chapter1_10(visible)
    % CHAPTER1_10   Change the noise model in planning, then the estimator.
    % [r,fig] = chapter1_10('off'); disp(r.sensors)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    p = lab.cartpole.reference();
    r = cartpole_noise(p,true);
    r.replay = struct('trace',r.filtered,'plant',lab.cartpole.test_plant(),...
        'dt',p.dt,'title',"1.10   iLQR with filtered observations");
    r.process = lab.cartpole.calibration(p.obj_simu,p.dt);
    % Repeat the two main designs with the length recovered in lesson 1.9.
    % Only the deterministic prediction model changes. The calibrated motor
    % direction and the random draws in the execution are still identical.
    calibrated = r.process;
    calibrated.model = lab.cartpole.test_plant();
    matched(1) = lab.cartpole.design_policy("iLQR",p,calibrated);
    calibrated.stochastic = true;
    matched(2) = lab.cartpole.design_policy("iLQG",p,calibrated);
    seeds = unique(r.trials.seed);
    [r.matched,r.matchedTrials] = lab.cartpole.evaluate_cartpole(matched,...
        p.Xref,p.obj_simu,p.dt,r.process,seeds);
    costs = reshape(r.trials.J,[],numel(r.plans));
    r.paired = costs(:,[3 4])-costs(:,1);
    r.matchedDelta = diff(reshape(r.matchedTrials.J,[],2),1,2);
    if nargout==0
        fprintf('Max gain change with additive noise alone %.3g\n',r.additiveGainError)
        disp(r.summary)
        disp(r.matched)
        disp(r.sensors)
    end

    [fig,ax,c] = lesson_figure(visible,"1.10   Motor uncertainty and state estimation",...
        ["A   Change only the assumed motor noise" "B   Same random draws, different plans" ...
         "C   Fixed iLQR, noisy observations" "D   Incomplete runs out of 20"]);
    plans = r.plans;
    names = ["Calibrated" "Twice the motor std"];
    lesson_lines(ax(1),p.tseq,[plans(3).U;plans(4).U]-plans(1).U,names,"Force vs iLQR (N)");
    xlim(ax(1),[0 8])
    for i = 1:2
        plot(ax(2),1:size(costs,1),r.paired(:,i),'-o','Color',c(i,:),...
            'LineWidth',1.3,'MarkerSize',4)
    end
    yline(ax(2),0,':','HandleVisibility','off')
    xlabel(ax(2),'Matched trial')
    ylabel(ax(2),'Cost minus iLQR cost')
    legend(ax(2),names,'Location','southoutside','Orientation','horizontal','Box','off')
    lesson_lines(ax(3),p.tseq,[r.raw.U;r.filtered.U],["Raw" "EKF"],"Command (N)");
    data = reshape(r.sensors.failed,4,[]).';
    bar(ax(4),data,'EdgeColor','none')
    set(ax(4),'XTick',1:2,'XTickLabel',["0.02" "0.10"],'YLim',[0 size(costs,1)])
    xlabel(ax(4),'Observation noise standard deviation')
    ylabel(ax(4),'Failures')
    legend(ax(4),["iLQR" "iLQG" "iLQR + EKF" "iLQG + EKF"],...
        'Location','southoutside','Orientation','horizontal','Box','off','FontSize',9)
end
