function [r,fig] = chapter3_20(visible,folder)
    % CHAPTER3_20   From grid connectivity and Hybrid A* to physical tracking.
    % r = chapter3_20(false); disp(r.search); disp(r.geometry); disp(r.summary)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = ''; end
    b = lab.racing.plan_cases("detours");
    r.lesson = 20;
    r.scene = b.scene;
    r.paths = b.search;
    r.summary = table;
    fig = [];
    if isempty(b.cases)
        r.stop = b.stop;
        r.search = searchTable(b.search,"half");
        if nargout==0, disp(r.search); disp(r.stop); end
        return
    end
    full = lab.racing.detour_scene("full");
    for j = 1:2
        blocked(j) = lab.racing.detour_search(full,b.search(j).method); %#ok<AGROW>
    end
    r.search = [searchTable(b.search,"half");searchTable(blocked,"full")];
    r.stop = lab.racing.detour_stop(full,1.6);
    paths = [b.search(1).raw;b.search(1).smooth;b.search(2).raw;b.search(2).smooth];
    labels = ["A* raw";"A* fit";"Hybrid raw";"Hybrid fit"];
    r.geometry = table(labels,[paths.lengthM]',[paths.minM]',...
        arrayfun(@(a) min(a.wheel),paths),arrayfun(@(a) max(a.wheel),paths),...
        [paths.endM]',rad2deg([paths.endRad]'),[paths.reason]',...
        'VariableNames',{'path','lengthM','gapM','minWheelRad','maxWheelRad','endM','endDeg','reason'});
    r.ini = lab.racing.planning_runs(b,"detours",folder);
    r.replayMax = zeros(6,1);
    results = cell(6,1);
    model = cell(6,1);
    for k = 1:6
        trial = b.cases(k);
        r.packets{k} = trial.packet;
        t = trial.tracker;
        a = r.ini{k};
        r.replayMax(k) = a.replay;
        results{k} = score(trial,a,b.scene);
        r.estimate{k} = lab.racing.follow_route(t,b.grid,trial.initial,trial.delay);
        model{k} = score(trial,r.estimate{k},b.scene);
    end
    r.summary = vertcat(results{:});
    r.model = vertcat(model{:});
    % Isolate delay and the tyre model at the highest cap on the same path.
    config = ["rolling";"bounded";"queued"];
    trial = b.cases(6);
    t = trial.tracker;
    r.ablation = r.summary(4:6,:);
    for k = 1:3
        motion = "bounded";
        if k==1, motion = "kinematic"; end
        a = lab.racing.follow_route(t,b.grid,trial.initial,double(k==3),.75,motion);
        variant = score(trial,a,b.scene);
        variant.id = config(k);
        r.ablation(k,:) = variant;
    end
    if nargout==0, disp(r.search); disp(r.geometry); disp(r.summary); end
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    fig = draw(r,visible);
end

function result = searchTable(d,label)
    result = table(repmat(label,numel(d),1),[d.method]',[d.status]',[d.expanded]',[d.ms]',...
        'VariableNames',{'block','method','status','expanded','ms'});
end

function row = score(task,a,scene)
    d = a.X(end,1:3)-scene.goal;
    endCm = 100*norm(d(1:2));
    endDeg = abs(rad2deg(atan2(sin(d(3)),cos(d(3)))));
    outcome = a.status;
    if outcome=="finished"
        outcome = "missed";
        if endCm<=100*scene.goalM && endDeg<=rad2deg(scene.goalRad), outcome = "rejoined"; end
    end
    row = table(task.id,task.packet.cap,outcome,a.t(end),max(a.X(:,4)),a.rmsCm,a.peakCm,...
        a.sat,a.rate,min(a.gap),endCm,endDeg,'VariableNames',...
        {'id','cap','result','seconds','peakSpeed','rmsCm','peakCm','sat','slewSteps','gapM','endCm','endDeg'});
end

function fig = draw(r,visible)
    [fig,ax,c] = lesson_figure(visible,"3.20   One hairpin, two searches, three speed caps",...
        ["A   Raw paths" "B   Steering before smoothing" "C   A* vs. Hybrid after fitting" ...
         "D   INI at the highest cap" "E   Peak tracking error" "F   Actual return to the line"]);
    grid = r.scene.truth;
    p = lab.racing.sim1_parameters();
    for j = [1 4]
        imagesc(ax(j),grid.x,grid.y,double(~grid.free))
        colormap(ax(j),[1 1 1;.82 .86 .90])
        axis(ax(j),'xy','equal')
        xlim(ax(j),[-2.3 2.1]), ylim(ax(j),[1.7 6.3])
        xlabel(ax(j),'x (m)'), ylabel(ax(j),'y (m)')
        plot(ax(j),r.scene.goal(1),r.scene.goal(2),'kx','MarkerSize',9,'HandleVisibility','off')
    end
    for i = 1:2
        raw = r.paths(i).raw;
        fit = r.paths(i).smooth;
        plot(ax(1),raw.pose(:,1),raw.pose(:,2),'Color',c(i,:),'LineWidth',1.7)
        stairs(ax(2),raw.s,raw.wheel,'Color',c(i,:),'LineWidth',1.5)
        plot(ax(3),fit.s,fit.wheel,'Color',c(i,:),'LineWidth',1.7)
        a = r.ini{i+4};
        plot(ax(4),fit.pose(:,1),fit.pose(:,2),'--','Color',c(i,:),'HandleVisibility','off')
        plot(ax(4),a.X(:,1),a.X(:,2),'Color',c(i,:),'LineWidth',1.7)
        plot(ax(4),a.X(end,1),a.X(end,2),'o','Color',c(i,:),'HandleVisibility','off')
    end
    for j = [1 4]
        legend(ax(j),["A*" "Hybrid A*"],'Box','off','Location','southoutside','Orientation','horizontal')
    end
    for j = 2:3
        yline(ax(j),p.steer,':','Color',c(3,:))
        xlabel(ax(j),'Distance on each path (m)'), ylabel(ax(j),'Wheel angle (rad)')
    end
    ylim(ax(3),[-.55 .55])
    bars = bar(ax(5),reshape(r.summary.peakCm,2,[])');
    for k = 1:2, bars(k).FaceColor = c(k,:); end
    set(ax(5),'XTick',1:3,'XTickLabel',["1.6" "2.4" "3.4"])
    xlabel(ax(5),'Speed cap (m/s)'), ylabel(ax(5),'Peak error (cm)')
    legend(ax(5),["A*" "Hybrid A*"],'Location','northwest','Box','off')
    x = r.summary.endCm;
    y = r.summary.endDeg;
    patch(ax(6),[0 10 10 0],[0 0 10 10],[.85 .95 .89],'EdgeColor','none')
    for k = 1:6
        i = 2-mod(k,2);
        plot(ax(6),x(k),y(k),'o','Color',c(i,:),'MarkerFaceColor',c(i,:))
    end
    xlim(ax(6),[-1 max(12,1.1*max(x))]), ylim(ax(6),[-1.5 max(12,1.1*max(y))])
    xlabel(ax(6),'Position error (cm)'), ylabel(ax(6),'Heading error (deg)')
end
