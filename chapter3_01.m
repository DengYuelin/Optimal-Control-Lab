function [r,fig] = chapter3_01(showPlot)
    % CHAPTER3_01   Reconstruct the controller's view before the 2.20 contact.
    % r = chapter3_01(false); disp(r.focus); disp(r.summary)
    % lab.racing.replay_benchmark(r.pair,'on','',r.focus.t)
    if nargin<1, showPlot = get(groot,'DefaultFigureVisible'); end
    folder = fullfile(fileparts(mfilename('fullpath')),'data','RCA2','acceptance');
    loadTable = @(id) readtable(fullfile(folder,id+".csv"),'TextType','string');
    b = loadTable("boundary");
    r.lesson = 1;
    r.pair = lab.racing.acceptance_pair(folder,["case_pass" "case_hit"],...
        compose("μ = %.6f",b.mu'),b.status',"3.1");
    % Reuse 2.20's request clipping, hold and FIFO checks without opening its plot.
    frozen = struct('lesson',20,'pair',r.pair,'boundary',b);
    [r.audit,history] = lab.racing.incident_audit(frozen);
    a = r.pair.runs{2};
    assert(b.status(2)=="contact" && b.delay(2)==1 && ~any(a.late),...
        'lab:Clock','Expected the one-tick incident with no missed deadlines.')
    r.terminal = a(end,["t","s","ey","epsi","v","wheel"]);
    k = (1:height(a)-1)';

    % A row represents the decision at its start, never the final state.
    r.timeline = a(k,["t","sh","yh","ph","vh","dh","steer","acc","sent","brake","us"]);
    r.timeline.sourceTime = [NaN;a.t(k(1:end-1))]; % initial FIFO entry was zero
    r.timeline.deliveryTime = [a.t(k(2:end));NaN]; % last release was never observed
    r.focus = r.timeline(abs(r.timeline.t-17.20)<1e-8,:);
    assert(height(r.focus)==1,'lab:Clock','Missing 17.20 s decision.')

    % Rebuild the ten actor features using only estimates and the known road.
    % Progress selects the six curvatures. It is not an eleventh feature.
    r.previewM = [0 .3 .6 1 1.6 2.4];
    query = r.timeline.sh + r.previewM;
    road = lab.racing.opt_at(r.pair.route,query,true);
    r.actorInput = [r.timeline{:,["yh","ph","vh","dh"]},reshape(road(:,5),size(query))];

    % After the run, compare against independently recorded truth.
    r.score = a(k,["t","s","ey","epsi","v","wheel"]);
    r.score.obsError = history{2}.obsError;
    r.score.meanVxRate = diff(a.v)./diff(a.t);
    errors = r.timeline{:,["sh","yh","ph","vh","dh"]} - r.score{:,["s","ey","epsi","v","wheel"]};
    errors(:,3) = atan2(sin(errors(:,3)),cos(errors(:,3)));
    r.uncertainty = table(["s";"ey";"epsi";"vx";"delta"],["m";"m";"rad";"m/s";"rad"],...
        mean(errors,1)',std(errors,1,1)',sqrt(mean(errors.^2,1))',...
        'VariableNames',{'channel','unit','meanError','spread','rmse'});
    % Same-path correction diagnoses the observation tape only.
    r.correctedRmseM = sqrt(mean((r.score.obsError-b.bias(2)).^2));

    % Each row comes from a separate closed loop, not an edit to the tape.
    f = loadTable("factors");
    names = ["incident";"noBias";"noDelay"];
    [found,idx] = ismember(names,f.change);
    assert(all(found),'lab:Cases','Missing incident or one-factor comparison.')
    r.summary = f(idx,["change","seed","mu","bias","delay","servo","status","seconds","stop","valid"]);
    q = r.summary;
    assert(all(q.seed==b.seed(2) & q.mu==b.mu(2) & q.servo==b.servo(2)) && ...
        isequal(q.bias,[b.bias(2);0;b.bias(2)]) && isequal(q.delay,[1;1;0]) && ...
        q.status(1)==b.status(2) && abs(q.seconds(1)-a.t(end))<1e-7 && ...
        abs(q.stop(1)-a.s(end))<1e-7,'lab:Cases','Check frozen settings and baseline.')
    if nargout==0
        disp(r.focus)
        disp(r.uncertainty)
        disp(r.summary)
    end
    fig = [];
    if isequal(showPlot,false), return; end
    if isequal(showPlot,true), showPlot = 'on'; end
    [fig,ax,c] = lesson_figure(showPlot,"3.1   What did the controller know before contact?",...
        ["A   Lateral offset on the approach" "B   One command still in the queue" ...
         "C   Observation error over all decisions" "D   Separate closed loops, same noise seed"]);
    t = r.timeline;
    plot(ax(1),a.t,a.ey,'Color',c(3,:),'LineWidth',1.8)
    plot(ax(1),t.t,t.yh,'o-','Color',c(2,:),'LineWidth',1.2,'MarkerSize',4)
    plot(ax(1),a.t(end),a.ey(end),'x','Color',c(1,:),'LineWidth',2,'MarkerSize',9)
    ylabel(ax(1),'Rear axle offset (m)')
    legend(ax(1),["Scoring truth" "Estimate" "Contact"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')
    % Extend the last held value to the contact time, not the CSV's zero filler.
    stairs(ax(2),a.t,[t.acc;t.acc(end)],'Color',c(1,:),'LineWidth',1.6)
    stairs(ax(2),a.t,[t.brake;t.brake(end)],'--','Color',c(3,:),'LineWidth',1.7)
    yline(ax(2),0,':','HandleVisibility','off')
    ylabel(ax(2),'Acceleration command (m/s^2)')
    legend(ax(2),["Request" "Queue output"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')
    for j = 1:2
        xlim(ax(j),[16.92 17.42])
        xticks(ax(j),16.92:.08:17.40)
        xtickformat(ax(j),'%.2f')
        xlabel(ax(j),'Simulation time (s)')
        xline(ax(j),r.focus.t,':','17.20 s','LabelOrientation','horizontal',...
            'LabelHorizontalAlignment','left','Color',c(1,:),'HandleVisibility','off')
    end
    ylim(ax(1),[.55 1.15]), ylim(ax(2),[-.8 4.8])
    scatter(ax(3),t.t,100*r.score.obsError,8,c(2,:),'filled')
    yline(ax(3),100*b.bias(2),'--','Color',c(3,:),'LineWidth',1.5)
    xlabel(ax(3),'Simulation time (s)'), ylabel(ax(3),'Estimate minus truth (cm)')
    legend(ax(3),["Per decision" "Injected bias"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')
    bars = barh(ax(4),1:3,q.stop,.55,'FaceColor','flat','EdgeColor','none');
    bars.CData = c(1+(q.status=="finished"),:);
    set(ax(4),'YDir','reverse','YTick',1:3,'YTickLabel',["Incident" "No bias" "No delay"])
    for j = 1:3
        text(ax(4),q.stop(j)+2,j,compose("%s  %.2f s",q.status(j),q.seconds(j)),...
            'Color',c(3,:),'FontSize',9)
    end
    xlim(ax(4),[0 145]), xlabel(ax(4),'Station at termination (m)')
end
