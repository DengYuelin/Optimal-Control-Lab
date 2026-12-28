function [r,fig] = chapter3_19(visible)
    % CHAPTER3_19   Replan around a new lidar obstacle, or brake on failure.
    % r = chapter3_19(false); disp(r.summary); disp(r.geometry)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    r.lesson = 19;
    r.half = lab.racing.detour_scene("half");
    r.full = lab.racing.detour_scene("full");
    r.partial = lab.racing.detour_search(r.half);
    r.blocked = lab.racing.detour_search(r.full);
    r.timeout = lab.racing.detour_search(r.half,"astar",0);
    r.stop = lab.racing.detour_stop(r.full,1.6);
    r.summary = table(["half";"full";"zeroBudget"],...
        [nnz(r.half.new);nnz(r.full.new);nnz(r.half.new)],...
        [r.partial.status;r.blocked.status;r.timeout.status],...
        [r.partial.ms;r.blocked.ms;r.timeout.ms],...
        [r.partial.expanded;r.blocked.expanded;r.timeout.expanded],...
        'VariableNames',{'caseId','newCells','status','searchMs','expanded'});
    if r.partial.status~="found"
        % Never draw, score or execute an absent path.
        r.stop = lab.racing.detour_stop(r.half,1.6);
        r.geometry = table;
        if nargout==0, disp(r.summary); disp(r.stop); end
        fig = [];
        return
    end
    a = r.partial;
    r.turns = diff(unwrap(a.nodes(2:end,3)));
    r.weak = lab.racing.detour_review(r.half,a.nodes,true,.20);
    r.strong = lab.racing.detour_review(r.half,a.nodes,true,1.20);
    trial = [a.raw;r.weak;a.smooth;r.strong];
    r.geometry = table(["raw";"weak";"smooth";"strong"],...
        [trial.lengthM]',[trial.minM]',arrayfun(@(a) min(a.wheel),trial),...
        arrayfun(@(a) max(a.wheel),trial),...
        [trial.endM]',rad2deg([trial.endRad]'),[trial.reason]',...
        'VariableNames',{'method','lengthM','minM','minWheelRad','maxWheelRad',...
        'endM','endDeg','reason'});
    if nargout==0, disp(r.summary); disp(r.geometry); disp(r.stop); end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    fig = draw(r,visible);
end

function fig = draw(r,visible)
    [fig,ax,c] = lesson_figure(visible,"3.19   A* on the latest scan",...
        ["A   A new barrier" "B   Same nodes, different fits" "C   Entire lane blocked" ...
         "D   Steering at corners" "E   Padded body clearance" "F   Braking backup"]);
    s = r.half;
    a = r.partial;
    p = lab.racing.sim1_parameters();
    for k = 1:3
        if k==3, s = r.full; end
        g = s.grid;
        layer = 1+double(~g.free)+double(g.occupied)+double(s.new);
        imagesc(ax(k),g.x,g.y,layer,[1 4])
        colormap(ax(k),[1 1 1;.81 .86 .90;c(3,:);c(1,:)])
        axis(ax(k),'xy','equal')
        xlim(ax(k),[-2.55 2.15]), ylim(ax(k),[1.45 6.45])
        xlabel(ax(k),'x (m)'), ylabel(ax(k),'y (m)')
        line(ax(k),s.start(1),s.start(2),'Marker','o','Color',c(3,:),...
            'MarkerFaceColor','w','LineWidth',1.5,'HandleVisibility','off')
        line(ax(k),s.goal(1),s.goal(2),'Marker','x','Color',c(3,:),...
            'MarkerSize',8,'LineWidth',1.6,'HandleVisibility','off')
        if k==1
            arm = p.lr+p.lidarX;
            laser = s.start(1:2)+arm*[cos(s.start(3)) sin(s.start(3))];
            [iy,ix] = find(s.new);
            ids = 1:3:numel(ix);
            plot(ax(k),[repmat(laser(1),size(ids));g.x(ix(ids))],...
                [repmat(laser(2),size(ids));g.y(iy(ids))],...
                'Color',[.88 .68 .55],'HandleVisibility','off')
            plot(ax(k),s.base(:,1),s.base(:,2),'--','Color',c(4,:),'LineWidth',2)
            legend(ax(k),"Old line",'Location','southoutside','Box','off')
        elseif k==2
            path = [a.raw a.smooth r.strong];
            colors = c([3 2 1],:);
            for j = 1:3
                plot(ax(k),path(j).pose(:,1),path(j).pose(:,2),'Color',colors(j,:),'LineWidth',1.7)
            end
            legend(ax(k),["Raw" "Fit" "Strong"],'Location','southoutside','Orientation','horizontal','Box','off')
        else
            plot(ax(k),r.stop.X(:,1),r.stop.X(:,2),'Color',c(2,:),'LineWidth',3)
            plot(ax(k),r.stop.X(end,1),r.stop.X(end,2),'s','Color',c(2,:),'MarkerFaceColor',c(2,:))
            legend(ax(k),["Brake" "Stop"],'Location','southoutside','Orientation','horizontal','Box','off')
        end
    end
    for j = 1:3
        plot(ax(4),path(j).s,path(j).wheel,'Color',colors(j,:),'LineWidth',1.4)
        plot(ax(5),path(j).s,path(j).gap,'Color',colors(j,:),'LineWidth',1.7)
    end
    yline(ax(4),p.steer,'k:')
    yline(ax(5),0,'k:')
    for k = 4:5
        xlabel(ax(k),'Path distance (m)')
        legend(ax(k),["Raw" "Fit" "Strong"],'Location','southoutside','Orientation','horizontal','Box','off')
    end
    ylabel(ax(4),'Wheel angle (rad)'), ylabel(ax(5),'Separation bound (m)')
    plot(ax(6),r.stop.t,r.stop.v,'o-','Color',c(2,:),'LineWidth',1.8,'MarkerSize',4)
    xline(ax(6),p.Ts,':','Queue','LabelVerticalAlignment','bottom')
    xlim(ax(6),[0 .55]), ylim(ax(6),[-.1 1.8])
    xlabel(ax(6),'Time (s)'), ylabel(ax(6),'Speed (m/s)')
end
