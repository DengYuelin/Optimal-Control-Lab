function [r,fig] = chapter2_08(visible,folder)
    % CHAPTER2_08   A predicted corridor crossing is not an INI wall contact.
    % [r,fig] = chapter2_08(); lab.racing.replay_benchmark(r.pair)
    % chapter2_08('on','results/solvers')  % use the new local solver run
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = ""; end
    r = lab.racing.solvers(folder,["soft0_2801" "sqp0_2801"],["Penalty" "Explicit"]);
    r.lesson = 8;
    r.pair.lesson = "2."+r.lesson;
    r.summary = r.trials(r.trials.seed==2801,:);
    r.gates = readtable(fullfile(r.folder,'gates.csv'),'TextType','string');
    r.minimumNextY = .099+.04*(3-.02*6)*sin(.3);
    % The original 20-step linear/NMPC comparison is a separate experiment.
    d = fullfile(fileparts(mfilename('fullpath')),'data','RCA2','advanced');
    r.baseline = lab.racing.benchmark(7,d);
    if nargout==0
        disp(r.baseline.summary(:,["mode" "seed" "rmsCm" "seconds"]))
        disp(r.summary(:,["mode" "predicted" "acceptedGap" "rejects" "actual" "contact"]))
    end
    [fig,ax,clr] = lesson_figure(visible,"2.8   Boundaries in prediction and execution",...
        ["A   One linearization vs nonlinear MPC" "B   One state, two sets of constraints" ...
         "C   Rejected and accepted predictions" "D   INI positions on the same road"]);
    for j = 1:2
        b = r.baseline.pair.runs{j};
        plot(ax(1),b.s,100*b.ey,'LineWidth',1.4)
        g = r.gates(r.gates.scenario=="approach" & r.gates.mode==r.summary.mode(j),:);
        plot(ax(2),g.step,100*g.y,'-o','LineWidth',1.3,'MarkerSize',4)
        a = r.pair.runs{j};
        plot(ax(3),a.t,1000*a.violation,'LineWidth',1.4)
        plot(ax(4),a.s,100*a.ey,'LineWidth',1.5)
    end
    k = a.rejected==1;
    plot(ax(3),a.t(k),1000*a.violation(k),'o','MarkerSize',7,'Color',clr(3,:))
    yline(ax(2),[-10 10],':','HandleVisibility','off')
    yline(ax(4),[-8.5 8.5],':','HandleVisibility','off')
    xlim(ax(1),[28 44]), xlim(ax(2),[1 16]), xlim(ax(4),[28 44])
    ylim(ax(4),[-11 11])
    labels = {["Linear" "Nonlinear"],r.pair.labels,[r.pair.labels "Rejected"],r.pair.labels};
    for i=1:4
        legend(ax(i),labels{i},'Location','southoutside','Orientation','horizontal','Box','off')
    end
    xlabel(ax(1),'Station (m)'), ylabel(ax(1),'Lateral error (cm)')
    xlabel(ax(2),'Forecast step'), ylabel(ax(2),'Lateral position (cm)')
    xlabel(ax(3),'Time (s)'), ylabel(ax(3),'Predicted excess (mm)')
    xlabel(ax(4),'Station (m)'), ylabel(ax(4),'Lateral error (cm)')
end
