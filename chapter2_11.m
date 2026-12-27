function [r,fig] = chapter2_11(visible,folder)
    % CHAPTER2_11   Rejected solves, held commands and recovery in INI.
    %   r = chapter2_11(); disp(r.events); lab.racing.replay_benchmark(r.pair)
    %   chapter2_11('on','results/guard')  % logs from run.sh faults
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = []; end
    r = lab.racing.guard_data(11,folder);
    a = r.runs{2};
    [fig,ax,c] = lesson_figure(visible,"2.11    What reaches the car when a solve fails?",...
        ["A    Timing baseline  /  separate seed" "B    Two consecutive late commands" ...
         "C    Five rejections, four recoveries" "D    Warm-start eligibility"]);
    old = r.original.summary;
    bar(ax(1),1:4,old.p95Us,.58,'FaceColor',c(3,:),'EdgeColor','none')
    xticks(ax(1),1:4)
    xticklabels(ax(1),["Cold" "Warm" "Late" "Failed"])
    ylabel(ax(1),"P95 per call  (μs)")
    stairs(ax(2),a.tick,a.steer,'--','LineWidth',1.5)
    stairs(ax(2),a.tick,a.sent,'LineWidth',2)
    plot(ax(2),a.tick,a.wheel,'o-','LineWidth',1.2,'MarkerSize',4)
    xlim(ax(2),[79 87])
    ylabel(ax(2),"Steering  (rad)")
    xlabel(ax(2),"Control tick  /  40 ms")
    legend(ax(2),["Requested" "Issued" "Wheel"],'Location','best','Box','off')
    reject = a.discard==1;
    recover = a.reason=="recover";
    stairs(ax(3),a.tick,a.brake,'Color',c(3,:),'LineWidth',1.2)
    plot(ax(3),a.tick(reject),a.brake(reject),'o','MarkerFaceColor',c(1,:),'Color',c(1,:))
    plot(ax(3),a.tick(recover),a.brake(recover),'^','MarkerFaceColor',c(2,:),'Color',c(2,:))
    legend(ax(3),["Issued" "Reject" "Recover"],'Location','northwest','NumColumns',3,'Box','off')
    ylim(ax(3),[-7 7])
    ylabel(ax(3),"Acceleration  (m/s^2)")
    stairs(ax(4),a.tick,a.warm,'Color',c(3,:),'LineWidth',1.7)
    plot(ax(4),a.tick(reject),a.warm(reject),'o','MarkerFaceColor',c(1,:),'Color',c(1,:))
    plot(ax(4),a.tick(recover),a.warm(recover),'^','MarkerFaceColor',c(2,:),'Color',c(2,:))
    yticks(ax(4),[0 1])
    yticklabels(ax(4),["Cold" "Warm"])
    ylim(ax(4),[-.25 1.25])
    for j = 3:4
        xlim(ax(j),[76 145])
        xticks(ax(j),[82 101 120 138])
        xlabel(ax(j),"Control tick  /  40 ms")
    end
    if nargout==0, disp(r.summary); disp(r.events); end
end
