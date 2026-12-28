function [r,fig] = chapter3_15(visible,source)
    % CHAPTER3_15   Verify a closed baseline, the seam and the padded body.
    % r = chapter3_15(false); disp(r.summary); disp(r.regions); disp(r.sweep)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, source = "auto"; end
    r.lesson = 15;
    r.road = lab.racing.learned_track(source);
    % The 2.13 image is a separate control group, never an input to SLAM.
    [geom,grid] = lab.racing.lap_map();
    margins = [0;r.road.margin;.45;.55];
    r.original = examine(geom,grid,margins,"original");
    r.learned = examine(r.road.geom,r.road.grid,margins,"learned");
    r.summary = [r.original.row;r.learned.row];
    r.sweep = table(margins,100*r.original.minimum,100*r.learned.minimum,...
        r.original.blocked,r.learned.blocked,'VariableNames',...
        {'marginM','originalCm','learnedCm','originalHits','learnedHits'});
    radius = [0;.10;.20;r.road.radius;.90];
    holes = zeros(size(radius));
    cells = holes;
    for i = 1:numel(radius)
        [region,holes(i)] = lab.racing.track_region(r.road.grid,[0 0],radius(i));
        cells(i) = nnz(region);
    end
    r.regions = table(radius,cells,holes,'VariableNames',{'radiusM','cells','holes'});
    if nargout==0, disp(r.summary); disp(r.regions); disp(r.sweep); end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    fig = draw(r,grid,visible);
end

function out = examine(geom,grid,margins,name)
    xy = geom(:,1:2);
    d = circshift(xy,-1)-xy;
    ds = vecnorm(d,2,2);
    angle = atan2(d(:,2),d(:,1));
    jump = angle(1)-angle(end);
    seam = atan2(sin(jump),cos(jump));
    tangent = d+circshift(d,1);
    pose = [xy atan2(tangent(:,2),tangent(:,1))];
    % The final interval also runs forward, from the last station to row 1.
    step = circshift(pose,-1)-pose;
    step(:,3) = atan2(sin(step(:,3)),cos(step(:,3)));
    out.pose = repelem(pose,5,1)+repmat((0:4)'/5,size(pose,1),1).*repelem(step,5,1);
    out.s = [0;cumsum(ds(1:end-1))];
    out.minimum = zeros(size(margins));
    out.blocked = zeros(size(margins));
    for i = 1:numel(margins)
        gap = lab.racing.body_gap(grid,out.pose,margins(i),.60);
        out.minimum(i) = min(gap);
        out.blocked(i) = nnz(gap<=0);
        if i==2
            out.gap = gap;
            [~,out.focus] = min(gap);
        end
    end
    out.geom = geom;
    [width,out.narrow] = min(geom(:,3)+geom(:,4));
    out.row = table(name,size(geom,1),sum(ds),100*ds(end),rad2deg(seam),width,...
        min(geom(:,3)),min(geom(:,4)),100*out.minimum(2),...
        'VariableNames',{'source','samples','lengthM','seamCm','turnDeg','widthM',...
                         'leftM','rightM','gapCm'});
end

function fig = draw(r,grid,visible)
    [fig,ax,c] = lesson_figure(visible,"3.15   Is a closed map ready for racing?",...
        ["A   Supplied map" "B   First-lap map" "C   Pruning dead ends" ...
         "D   Widths along the baseline" "E   Tightest body clearance" "F   Adding margin on all sides"]);
    % Avoid clipped titles when drawing equal-aspect maps in tiled panels.
    layout = ax(1).Parent;
    heading = layout.Title.String;
    layout.Title.String = '';
    layout.OuterPosition = [0 0 1 .965];
    annotation(fig,'textbox',[0 .92 1 .075],'String',heading,'FontName','Arial',...
        'FontSize',16,'EdgeColor','none','HorizontalAlignment','center',...
        'VerticalAlignment','middle','Color',c(3,:))
    road = r.road;
    x = r.learned;
    for i = 1:2
        if i==1, m = grid; g = r.original.geom; frame = "World";
        else, m = road.grid; g = x.geom; frame = "Launch"; end
        background(ax(i),m)
        plot(ax(i),g([1:end 1],1),g([1:end 1],2),'Color',c(i,:),'LineWidth',1.5)
        plot(ax(i),g(1,1),g(1,2),'o','Color',c(i,:),'MarkerFaceColor','w')
        xlim(ax(i),[min(g(:,1))-2.8 max(g(:,1))+2.8])
        ylim(ax(i),[min(g(:,2))-2.8 max(g(:,2))+2.8])
        xlabel(ax(i),frame+" x (m)"), ylabel(ax(i),frame+" y (m)")
    end
    m = road.grid;
    background(ax(3),m)
    [j,k] = find(road.skeleton & ~road.cycle);
    plot(ax(3),m.x(k),m.y(j),'.','Color',c(1,:),'MarkerSize',7)
    [j,k] = find(road.cycle);
    plot(ax(3),m.x(k),m.y(j),'.','Color',c(2,:),'MarkerSize',7)
    xlim(ax(3),[3 9]), ylim(ax(3),[5 11])
    xlabel(ax(3),'Launch x (m)'), ylabel(ax(3),'Launch y (m)')
    legend(ax(3),["Removed" "Cycle"],'Box','off','Location','southoutside','Orientation','horizontal')
    plot(ax(4),x.s,x.geom(:,3:4),'LineWidth',1.2)
    xline(ax(4),x.s(x.narrow),':','Color',c(3,:))
    xlabel(ax(4),'Station (m)'), ylabel(ax(4),'Distance to first nonfree cell (m)')
    xlim(ax(4),[0 x.row.lengthM])
    legend(ax(4),["Left" "Right"],'Box','off','Location','southoutside','Orientation','horizontal')
    background(ax(5),m)
    q = x.pose(x.focus,:);
    p = lab.racing.sim1_parameters();
    plot(ax(5),x.geom(:,1),x.geom(:,2),'--','Color',c(3,:))
    plot(ax(5),q(1),q(2),'ko','MarkerFaceColor',c(3,:),'MarkerSize',4,'HandleVisibility','off')
    for i = 1:2
        margin = r.sweep.marginM(i);
        box = [1 1;1 -1;-1 -1;-1 1;1 1].*([p.length p.width]/2+margin)+[p.lr 0];
        b = box*[cos(q(3)) sin(q(3));-sin(q(3)) cos(q(3))]+q(1:2);
        plot(ax(5),b(:,1),b(:,2),'Color',c(i,:),'LineWidth',1.7)
    end
    xlim(ax(5),q(1)+[-1.25 1.25]), ylim(ax(5),q(2)+[-1.25 1.25])
    xlabel(ax(5),'Launch x (m)'), ylabel(ax(5),'Launch y (m)')
    legend(ax(5),["Line" "Car" "Padded"],'Box','off','Location','southoutside','Orientation','horizontal')
    bar(ax(6),r.sweep{:,2:3},'EdgeColor','none')
    xticks(ax(6),1:height(r.sweep)), xticklabels(ax(6),string(100*r.sweep.marginM))
    xlabel(ax(6),'Added margin (cm)'), ylabel(ax(6),'Minimum signed gap (cm)')
    legend(ax(6),["Supplied" "Learned"],'Box','off','Location','southoutside','Orientation','horizontal')
end

function background(ax,m)
    imagesc(ax,m.x,m.y,double(m.occupied)-double(m.free),[-1 1])
    colormap(ax,[1 1 1;.86 .91 .94;.12 .20 .29])
    set(ax,'YDir','normal','YGrid','off')
    axis(ax,'equal')
end
