function [r,fig] = chapter2_18(visible,folder)
    % CHAPTER2_18   Compare fixed and learned speed references with direct SAC.
    %   r = chapter2_18(); lab.racing.replay_benchmark(r.pair)
    %   chapter2_18('on','results/guard')  % logs from run.sh hybrid
    %   disp(r.residual.summary)            % optional action-residual experiment
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = []; end
    r = lab.racing.guard_data(18,folder);
    [fig,ax,c] = lesson_figure(visible,"2.18    Who chooses speed and who chooses the action?",...
        ["A    Distillation on the map" "B    INI speeds  /  guard off" ...
         "C    Lap time" "D    Minimum braking reserve"]);
    a = r.targets;
    plot(ax(1),a.s,a.teacher,'.','Color',[.63 .67 .73])
    plot(ax(1),a.s,a.fixed,'Color',c(1,:),'LineWidth',1.5)
    plot(ax(1),a.s,r.speed,'Color',c(2,:),'LineWidth',1.5)
    names = ["Fixed + MPC" "Policy + MPC" "Direct SAC"];
    for j = 1:3
        b = r.runs{2*j-1};
        plot(ax(2),b.s,b.v,'Color',c(j,:),'LineWidth',1.2)
    end
    legend(ax(1),["SAC target" "Fixed" "Learned"],'Location','northoutside',...
        'NumColumns',3,'Box','off')
    legend(ax(2),names,'Location','northoutside','NumColumns',3,'Box','off')
    for j = 1:2
        xlim(ax(j),[0 98])
        xlabel(ax(j),"Progress  (m)")
        ylabel(ax(j),"Speed  (m/s)")
    end
    metric = [r.summary.finish r.summary.minReserve];
    for j = 1:2
        h = ax(j+2);
        values = reshape(metric(:,j),2,3)';
        bars = bar(h,1:3,values,.8,'EdgeColor','none');
        for k = 1:2
            bars(k).FaceColor = c(k,:);
            offset = [2 .075];
            text(h,bars(k).XEndPoints,bars(k).YEndPoints+offset(j)*sign(values(:,k)'),...
                compose("%.2f",values(:,k)),'HorizontalAlignment','center','Color',c(3,:))
        end
        xticks(h,1:3)
        xticklabels(h,names)
        h.XAxisLocation = 'bottom';
        legend(h,["Off" "Guard"],'Location','northoutside','NumColumns',2,'Box','off')
    end
    ylim(ax(3),[0 46])
    ylim(ax(4),[-1.05 .25])
    ylabel(ax(3),"Valid lap time  (s)")
    ylabel(ax(4),"Recorded h  (m)")
    if nargout==0
        disp(r.summary)
        fprintf("In-sample target RMSE = %.4f m/s\n",r.fitRmse)
        if isfield(r,'residual')
            disp("Optional comparison with cold starts and bounded corrections")
            disp(r.residual.summary)
        end
    end
end
