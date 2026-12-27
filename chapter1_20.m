function [r,fig] = chapter1_20(visible,rate)
    % CHAPTER1_20   Leave room to brake after the current command.
    % [r,fig] = chapter1_20('off',5); disp(r.summary)
    % The proposed force is clipped before filtering. U(k) is the applied force (N).
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, rate = 5; end
    r = lab.examples.cart_safety(rate);
    if nargout==0
        disp(r.summary)
        fprintf('Outside braking set at start: minimum position %.3f m\n',r.tooLate.minPosition)
    end
    [fig,ax,c] = lesson_figure(visible,"1.20   Who checks the last command before braking?",...
        ["A   At 50 ms, zoom in near the line" "B   CBF-QP changes the proposed force" ...
         "C   Hold every command for 400 ms" "D   Two samples can miss a crossing"]);
    fast = r.runs(1,:);
    slow = r.runs(2,:);
    showMotion(ax(1),fast,c)
    xlim(ax(1),[1.1 3.5])
    ylim(ax(1),[-0.025 0.09])
    lesson_lines(ax(2),fast(2).t,[fast(2).proposed;fast(2).U],...
        ["Clipped proposal" "Sent after CBF-QP"],"Force (N)");
    showMotion(ax(3),slow,c)
    xlim(ax(3),[0.4 2.4])
    ylim(ax(3),[-0.13 0.5])
    b = r.between;
    plot(ax(4),b.time,1000*b.p,'Color',c(3,:),'LineWidth',1.8)
    plot(ax(4),b.time([1 end]),1000*b.p([1 end]),'o','Color',c(2,:),...
        'LineWidth',2,'MarkerSize',8)
    yline(ax(4),0,':','Color',c(1,:),'LineWidth',1.4)
    xlim(ax(4),[-0.01 0.21])
    ylim(ax(4),[-7 12])
    xlabel(ax(4),'Time (s)')
    ylabel(ax(4),'Position (mm)')
    legend(ax(4),["True motion" "Samples" "Boundary"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')
end

function showMotion(ax,runs,c)
    % The cart has unit mass. Plot the exact parabola between sample times.
    lines = ["--" "-" "-."];
    for i = 1:3
        a = runs(i);
        tau = linspace(0,a.period,41)';
        t = a.t(1:end-1)+tau;
        p = a.X(1,1:end-1)+a.X(2,1:end-1).*tau+0.5*a.U.*tau.^2;
        plot(ax,t(:),p(:),'Color',c(i,:),'LineWidth',1.7,'LineStyle',lines(i))
    end
    yline(ax,0,':','HandleVisibility','off')
    xlabel(ax,'Time (s)')
    ylabel(ax,'Position (m)')
    legend(ax,[runs.method],'Location','southoutside','Orientation','horizontal','Box','off')
end
