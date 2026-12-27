function fig = plot_cartpole(tseq,Xref,Xopen,Xilqr,Xilqr_dist,Uraw,Uekf,...
    Xilqg,Uilqg,Xlearn,Ulearn,history,visible)
    % PLOT_CARTPOLE   Inspect the SAME trajectory and command sample times.
    if nargin<13, visible=get(groot,'DefaultFigureVisible'); end
    fig = figure('Name','Cart-pole experiments','Color','w','Visible',visible,...
        'Position',[60 60 1130 800]);
    tile = tiledlayout(fig,3,2,'Padding','compact','TileSpacing','compact');
    title(tile,'Swing-up with a 30% longer pole','FontSize',18,'FontWeight','bold')
    navy = [0.09 0.20 0.30]; teal = [0 .49 .47]; red = [.79 .28 .17];
    gray = [.44 .51 .59];
    tu = tseq(1:end-1);
    ax = gobjects(6,1);
    ax(1)=nexttile(tile);
    plot(tseq,Xopen(2,:),'Color',gray); hold on
    plot(tseq,Xilqr(2,:),'Color',teal,'LineWidth',1.6)
    plot(tseq,Xilqr_dist(2,:),'Color',red,'LineWidth',1.3)
    yline(pi,'--','HandleVisibility','off')
    title('A   Feedback and a persistent push')
    legend('Open loop','iLQR','iLQR, +2 N','Location','southoutside','Orientation','horizontal')
    ylabel('Pole angle (rad)')
    ax(2)=nexttile(tile);
    stairs(tu,Uraw,'Color',gray); hold on
    stairs(tu,Uekf,'Color',teal,'LineWidth',1.2)
    title('B   Paired sensor noise with and without EKF')
    legend('Raw feedback','EKF feedback','Location','southoutside','Orientation','horizontal')
    ylabel('Command (N)')
    ax(3)=nexttile(tile);
    plot(tseq,Xilqg(2,:)-Xref(2,:),'Color',navy,'LineWidth',1.3); hold on
    plot(tseq,Xlearn(2,:)-Xref(2,:),'Color',teal,'LineWidth',1.3)
    ylabel('Angle error (rad)')
    title('C   Tracking error with process noise')
    legend('iLQG','GP-iLQG','Location','southoutside','Orientation','horizontal')
    ax(4)=nexttile(tile);
    stairs(tu,Uilqg,'Color',navy,'LineWidth',1.3); hold on
    stairs(tu,Ulearn,'Color',teal,'LineWidth',1.3)
    title('D   Commands for the same two rollouts')
    ylabel('Command (N)')
    legend('iLQG','GP-iLQG','Location','southoutside','Orientation','horizontal')
    error = [history.rmse];
    for j=1:2
        ax(4+j)=nexttile(tile);
        plot(0:numel(history)-1,error(2+j,:),'o-','Color',teal,...
            'MarkerFaceColor',teal,'LineWidth',1.5);
        xticks(0:numel(history)-1); ylim([0 1.1*max(error(2+j,:))])
        xlabel('Training rollouts')
    end
    title(ax(5),'E   Validation error in cart velocity')
    ylabel(ax(5),'RMSE (m/s)')
    title(ax(6),'F   Validation error in angular velocity')
    ylabel(ax(6),'RMSE (rad/s)')
    for j=1:6
        if j<=4
            xlabel(ax(j),'Time (s)'); xlim(ax(j),[0 tseq(end)]);
        end
        set(ax(j),'FontName','Arial','FontSize',10,'XColor',navy,'YColor',navy,...
            'Box','off','YGrid','on','GridAlpha',.12,'Color','w')
        ax(j).Title.Color = navy;
    end
end
