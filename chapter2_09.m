function [r,fig] = chapter2_09(visible,folder)
    % CHAPTER2_09   Generated C, C++ workspace, preparation and feedback.
    % [r,fig] = chapter2_09(); lab.racing.replay_benchmark(r.pair)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = ""; end
    r = lab.racing.solvers(folder,["sqp0_2901" "rti0_2901"],["SQP" "RTI"]);
    r.lesson = 9;
    r.pair.lesson = "2."+r.lesson;
    r.summary = r.trials(r.trials.seed>=2901 & r.trials.samples==0,:);
    d = readtable(fullfile(r.folder,'derivatives.csv'));
    d.matlab = zeros(height(d),1);
    for i=1:height(d)
        J = lab.racing.solvers_jacobian(d{i,6:10},d{i,11:12},d.curvature(i));
        d.matlab(i) = max(abs(J-reshape(d{i,14:48},7,5)'),[],'all');
    end
    r.derivatives = d;
    r.packets = readtable(fullfile(r.folder,'packets.csv'),'TextType','string');
    commandError = abs(r.packets{:,["refSteer" "refAcc"]}-r.packets{:,["cppSteer" "cppAcc"]});
    r.maxError = max(commandError,[],1);
    if nargout==0
        disp(max(d{:,["model" "matlab" "difference" "generated"]}))
        disp(r.maxError)
        disp(r.summary(:,["mode" "seed" "meanPrep" "meanFeedback" "meanTotal" "p95" "rmsCm"]))
    end
    [fig,ax] = lesson_figure(visible,"2.9   From Jacobians to a 40 ms deadline",...
        ["A   Check all 35 derivatives" "B   Replay each RTI packet" ...
         "C   Before and after measurement" "D   End-to-end solver time"]);
    plot(ax(1),d.sample,max(1e-18,[d.matlab d.difference]),'.','MarkerSize',7)
    set(ax(1),'YScale','log','YLim',[1e-19 1e-7])
    xlabel(ax(1),'Test vector'), ylabel(ax(1),'Max error vs generated AD')
    legend(ax(1),["Hand (MATLAB)" "Central difference"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')
    % Each output keeps its own unit. Use a display floor only on the log-scale plot.
    plot(ax(2),max(1e-18,commandError),'.','MarkerSize',7)
    set(ax(2),'YScale','log')
    xlabel(ax(2),'Packet across three paired runs'), ylabel(ax(2),'Absolute command difference')
    legend(ax(2),["Steer (rad)" "Accel (m/s^2)"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')
    metric = r.summary{:,["meanPrep" "meanFeedback"]};
    cost = [mean(metric(1:2:end,:),1);mean(metric(2:2:end,:),1)];
    bar(ax(3),cost,'EdgeColor','none')
    set(ax(3),'XTick',1:2,'XTickLabel',r.pair.labels,'YScale','log','YLim',[1 3000])
    ylabel(ax(3),'Mean time (μs)')
    legend(ax(3),["Prepare" "Feedback"],'Location','southoutside','Orientation','horizontal','Box','off')
    for i=1:2
        b = r.pair.runs{i};
        plot(ax(4),b.t(1:end-1),b.total(1:end-1)/1000,'LineWidth',1.15)
    end
    set(ax(4),'YScale','log','YLim',[.01 80])
    yline(ax(4),40,':','Deadline','HandleVisibility','off')
    xlabel(ax(4),'Time (s), seed 2901'), ylabel(ax(4),'Total time (ms)')
    legend(ax(4),r.pair.labels,'Location','southoutside','Orientation','horizontal','Box','off')
end
