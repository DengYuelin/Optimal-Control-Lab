function [r,fig] = chapter1_11(visible)
    % CHAPTER1_11   Does a better residual model improve the controller?
    % [r,fig] = chapter1_11('off'); disp(r.validation); disp(r.effects)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    r = lab.examples.cartpole_gp();
    r.replay = struct('trace',r.runs(4),'plant',r.plant,'dt',r.tseq(2)-r.tseq(1),...
        'title',"1.11   Frozen GP mean and variance");

    % Each edge of the 2-by-2 experiment changes just one planning term.
    cost = reshape(r.trials.J,[],4);
    from = [1 3 1 2];
    to = [2 4 3 4];
    r.paired = cost(:,to)-cost(:,from);
    r.effects = table(r.summary.policy(from),r.summary.policy(to),...
        mean(r.paired,1)',sum(r.paired<0,1)',sum(isfinite(r.paired),1)',...
        'VariableNames',{'before','after','meanDeltaJ','lowerCost','finitePairs'});
    if nargout==0
        disp(r.validation)
        disp(r.summary)
        disp(r.effects)
    end

    [fig,ax,c] = lesson_figure(visible,"1.11   One frozen GP, two ways to use it",...
        ["A   Predict an independent rollout" "B   Vary only the angle, apply 2 N" ...
         "C   Add the GP mean" "D   Add the GP variance"]);
    v = r.validation;
    bar(ax(1),[v.refittedRMSE v.gpRMSE]./v.nominalRMSE,'EdgeColor','none')
    yline(ax(1),1,':','LineWidth',1.4,'Color',c(3,:))
    set(ax(1),'XTick',1:4,'XTickLabel',["Position" "Angle" "Speed" "Angular speed"])
    ylabel(ax(1),'One-step RMSE / nominal RMSE')
    legend(ax(1),["Refit length" "GP mean" "Nominal"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')

    q = r.probe;
    x = q.theta/pi;
    fill(ax(2),[x;flipud(x)],1000*[q.mu-2*q.sigma;flipud(q.mu+2*q.sigma)],...
        c(2,:),'FaceAlpha',0.16,'EdgeColor','none')
    plot(ax(2),x,1000*q.mu,'Color',c(2,:),'LineWidth',1.8)
    plot(ax(2),x,1000*q.truth,'--','Color',c(3,:),'LineWidth',1.6)
    xlim(ax(2),[-1 2])
    xlabel(ax(2),'Pole angle / \pi')
    ylabel(ax(2),'Cart speed residual (mm/s)')
    legend(ax(2),["Mean +/- 2 std" "GP mean" "Simulator"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')

    for i = 1:2
        a = ax(i+2);
        cols = 2*i-1:2*i;
        plot(a,1:size(cost,1),r.paired(:,cols),'-o','LineWidth',1.35,'MarkerSize',4)
        yline(a,0,':','Color',c(3,:),'HandleVisibility','off')
        xlabel(a,'Matched trial')
        ylabel(a,'Change in executed cost')
        names = ["Variance off" "Variance on";"Mean off" "Mean on"];
        legend(a,names(i,:),'Location','southoutside','Orientation','horizontal','Box','off')
    end
end
