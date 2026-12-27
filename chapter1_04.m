function [r,fig] = chapter1_04(visible,dt)
    % CHAPTER1_04   Can an unforced pendulum swing over the top?
    % [r,fig] = chapter1_04('off',0.05); disp(r.summary)
    if nargin < 1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin < 2, dt = 0.05; end
    r = lab.examples.pendulum_energy(dt);
    r.fine = lab.examples.pendulum_energy(dt/2);
    r.replay = struct('t',r.t,'theta',squeeze(r.X(1,:,:)).','labels',r.summary.method);
    if nargout==0
        fprintf('Exact period %.6f s, initial energy %.4f J, barrier %.2f J\n',...
            r.period,r.energy(1,1),r.barrier)
        disp(r.summary)
        disp(r.fine.summary(:,{'method','peakRelativeError','periodError'}))
    end

    [fig,ax,c] = lesson_figure(visible,"1.4   Free swing with no motor and no damping",...
        ["A   Where did the extra energy come from?" "B   Halve the time step" ...
         "C   Same crossing, different arrival times" "D   Last two cycles vs the exact swing"]);
    t = r.t;
    plot(ax(1),t,r.energy(1,:),'Color',c(1,:),'LineWidth',1.6)
    yline(ax(1),r.barrier,'--','Color',c(3,:),'LineWidth',1.4)
    yline(ax(1),r.energy(1,1),':','Color',c(2,:),'LineWidth',1.6)
    xlim(ax(1),t([1 end]))
    xlabel(ax(1),'Time (s)')
    ylabel(ax(1),'Mechanical energy (J)')
    key(ax(1),["Explicit Euler" "Upright energy" "Initial energy"])

    peak = [r.summary.peakRelativeError r.fine.summary.peakRelativeError];
    bars = bar(ax(2),1:4,peak,'grouped','EdgeColor','none');
    bars(1).FaceColor = c(3,:);
    bars(2).FaceColor = c(2,:);
    set(ax(2),'YScale','log','XTick',1:4,'XTickLabel',{'Euler','Semi-implicit','RK4','Midpoint'})
    ylabel(ax(2),'Peak relative energy error')
    key(ax(2),compose("h = %g s",[dt dt/2]))

    % Once Euler rotates it cannot be paired with later oscillations.
    tail = t>=t(end)-2*r.period;
    for i = 2:4
        plot(ax(3),r.crossingTime,1000*r.phaseLag(i,:),'-o','Color',c(i,:),...
            'MarkerSize',4,'LineWidth',1.5)
        deviation = r.X(1,tail,i)-r.reference(1,tail);
        plot(ax(4),t(tail),deviation,'Color',c(i,:),'LineWidth',1.5)
    end
    xlabel(ax(3),'Exact zero crossing, negative velocity (s)')
    ylabel(ax(3),'Arrival lag (ms)')
    xlabel(ax(4),'Time (s)')
    ylabel(ax(4),'Angle error (rad)')
    xlim(ax(4),[t(find(tail,1)) t(end)])
    for i = 3:4
        key(ax(i),["Semi-implicit" "RK4" "Midpoint"])
    end
end

function key(ax,labels)
    legend(ax,labels,'Location','southoutside','Orientation','horizontal','Box','off','FontSize',9)
end
