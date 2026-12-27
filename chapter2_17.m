function [r,fig] = chapter2_17(visible,folder)
    % CHAPTER2_17   Train in three domains. Replay C++ actions in Python.
    % r = chapter2_17(); disp(r.summary); lab.racing.replay_benchmark(r.pair)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    root = fullfile(fileparts(mfilename('fullpath')),'data','RCA2');
    if nargin<2, folder = fullfile(root,'acceptance'); end
    old = lab.racing.benchmark(15,fullfile(root,'advanced'));
    r.lesson = 17;
    r.original = old.summary;
    r.originalPair = old.pair;
    r.training = old.training;
    loadTable = @(id) readtable(fullfile(folder,id+".csv"),'TextType','string');
    r.domains = loadTable("domains");
    r.parity = loadTable("parity");
    r.summary = loadTable("transfer");
    q = r.summary;
    r.arms = ["fixed","grip","joint"];
    [~,uniqueRows] = unique(q(:,["mu","delay","servo"]),'rows','stable');
    r.settings = q(uniqueRows,["mu","delay","servo"]);
    assert(height(r.settings)==5 && all(isnan(q.valid)==(q.status~="finished")))
    assert(max(q{:,["angleError","accelError"]},[],'all')<1e-4,...
        'Replay failed. Check input order, normalization and actor weights.')
    r.completed = zeros(5,3);
    r.checkpoints = zeros(3,1);
    for j = 1:3
        sel = r.domains.arm==r.arms(j) & r.domains.selected==1;
        r.checkpoints(j) = r.domains.chunk(find(sel,1,'last'));
        for k = 1:5
            scene = r.settings(k,:);
            rows = q.arm==r.arms(j) & q.mu==scene.mu & q.delay==scene.delay & q.servo==scene.servo;
            assert(isequal(q.seed(rows),[2174;2175]))
            r.completed(k,j) = sum(q.status(rows)=="finished");
        end
    end
    stress = q(q.mu==.60 & q.delay==1 & q.servo==.7 & q.seed==2174 & q.arm~="fixed",:);
    assert(isequal(stress.arm,["grip";"joint"]))
    r.pair = lab.racing.acceptance_pair(folder,["transfer_grip" "transfer_joint"],...
        ["两档附着" "附着、延迟与舵机"],stress.status',"2.17");
    if nargout==0
        disp([r.settings,array2table(r.completed,'VariableNames',r.arms)])
        disp(q(:,["arm","seed","mu","delay","servo","status","valid","calls","angleError","accelError"]))
    end
    [fig,ax,c] = lesson_figure(visible,"2.17   SAC training and transfer to F1Tenth-INI",...
        ["A   Same validation task during training" "B   JAX vs C++ on all deployed observations" ...
         "C   Finished laps out of two trials" "D   Low grip, 40 ms FIFO, 70% servo gain"]);
    labels = ["Fixed" "Grip" "Joint"];
    for j = 1:3
        a = r.domains(r.domains.arm==r.arms(j),:);
        y = movmean(a.validationProgress,[7 0]);
        plot(ax(1),a.steps/1e6,y,'LineWidth',1.4,'Color',c(j,:))
        k = r.checkpoints(j);
        plot(ax(1),a.steps(k)/1e6,y(k),'o','Color',c(j,:),'MarkerFaceColor',c(j,:),...
            'HandleVisibility','off')
    end
    xlabel(ax(1),'Training transitions (millions)   /   dot = selected')
    ylabel(ax(1),'Mean progress (last 8 checks)'), ylim(ax(1),[0 1.05])
    semilogy(ax(2),q.angleError,'o','Color',c(1,:),'MarkerSize',4)
    semilogy(ax(2),q.accelError,'o','Color',c(2,:),'MarkerSize',4)
    set(ax(2),'YScale','log','XTick',[5.5 15.5 25.5],'XTickLabel',labels,...
        'XLim',[.5 30.5],'YLim',[1e-8 3e-4])
    xline(ax(2),[10.5 20.5],':','HandleVisibility','off')
    yline(ax(2),1e-4,'--','Tolerance','HandleVisibility','off')
    ylabel(ax(2),'Largest absolute error per run')
    bar(ax(3),r.completed,'EdgeColor','none')
    set(ax(3),'XTick',1:5,'XTickLabel',["Dry" "Low" "Low + lag" "Low + servo" "All three"],...
        'YTick',0:2,'YLim',[0 2.2])
    ylabel(ax(3),'Valid finishes')
    for j = 1:2
        a = r.pair.runs{j};
        plot(ax(4),a.s,a.ey,'LineWidth',1.5,'Color',c(j+1,:))
    end
    xlabel(ax(4),'Station (m)'), ylabel(ax(4),'True lateral offset (m)')
    names = {labels,["Steer (rad)" "Accel (m/s^2)"],labels,labels(2:3)};
    for k = 1:4
        legend(ax(k),names{k},'Location','southoutside','Orientation','horizontal','Box','off')
    end
end
