function [r,fig] = chapter2_12(visible,folder)
    % CHAPTER2_12   Braking reserve, steering checks and takeover.
    %   r = chapter2_12(); lab.racing.replay_benchmark(r.pair)
    %   chapter2_12('on','results/guard')  % logs from run.sh safety
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = []; end
    r = lab.racing.guard_data(12,folder);
    [fig,ax,c] = lesson_figure(visible,"2.12    Braking reserve and steering delay",...
        ["A    Braking reserve  /  40 ms queue" "B    Track clearance  /  40 ms queue" ...
         "C    Filter enabled at 6 seconds" "D    Cost of intervention"]);
    for j = 1:2
        a = r.runs{2+j};
        plot(ax(1),a.s,a.hTrue,'Color',c(j,:),'LineWidth',1.1)
        plot(ax(2),a.s,a.clearance,'Color',c(j,:),'LineWidth',1.1)
    end
    for j = 1:2
        yline(ax(j),0,':','Color',c(3,:))
        xlim(ax(j),[0 98])
        xlabel(ax(j),"Progress  (m)")
        legend(ax(j),["Clip only" "Guard"],'NumColumns',2,'Location','northoutside','Box','off')
    end
    ylabel(ax(1),"Recorded h  (m)")
    ylabel(ax(2),"Edge distance less 0.18 m  (m)")
    b = r.runs{5};
    take = b.takeover==1;
    stairs(ax(3),b.t,b.acc,'--','LineWidth',1.4)
    stairs(ax(3),b.t,b.brake,'LineWidth',1.8)
    stairs(ax(3),b.t,b.appliedAcc,'LineWidth',1.2)
    plot(ax(3),b.t(take),b.brake(take),'o','Color',c(2,:),'MarkerFaceColor',c(2,:))
    xlabel(ax(3),"Time  (s)")
    ylabel(ax(3),"Acceleration  (m/s^2)")
    xlim(ax(3),[5.9 6.34])
    ylim(ax(3),[-6.5 6.5])
    legend(ax(3),["Requested" "Issued" "Applied" "Takeover"],...
        'Location','northoutside','NumColumns',4,'Box','off')
    t = r.summary;
    x = reshape(t.finish(1:4),2,2)';
    bars = bar(ax(4),1:2,x,.76,'EdgeColor','none');
    for j = 1:2
        bars(j).FaceColor = c(j,:);
        text(ax(4),bars(j).XEndPoints,bars(j).YEndPoints+2,compose("%.2f",x(:,j)),...
            'HorizontalAlignment','center','Color',c(3,:))
    end
    xticks(ax(4),1:2)
    xticklabels(ax(4),["No queue" "40 ms queue"])
    ylabel(ax(4),"Valid lap time  (s)")
    ylim(ax(4),[0 46])
    legend(ax(4),["Clip only" "Guard"],'NumColumns',2,'Location','northoutside','Box','off')
    if nargout==0, disp(r.summary); end
end
