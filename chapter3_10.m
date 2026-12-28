function [r,fig] = chapter3_10(visible,folder,margin)
    % CHAPTER3_10   A long ray is not a car-width corridor. No map or pose fix.
    % r = chapter3_10(false); disp(r.summary); disp(r.sampling)
    % r = chapter3_10(false,'',.08); % extra clearance on each side, m
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = ''; end
    if nargin<3, margin = .05; end
    validateattributes(margin,{'double'},{'scalar','real','finite','nonnegative'})
    % Replay the old incident as a sensor-only geometry exercise. Each row
    % gets a NEW grid with its own rear axle at [0 0 0].
    [~,~,scan] = lab.racing.lidar_log();
    r.lesson = 10;
    r.margin = margin;
    r.t = 17.20;
    r.p = lab.racing.sim1_parameters();
    select = find(scan.t>=17.00 & scan.t<=17.36);
    score = zeros(numel(select),3);
    for j = 1:numel(select)
        k = select(j);
        frame = struct('angle',scan.angle,'range',scan.range(k,:));
        [grid,options,i,b] = compare(frame,margin);
        score(j,:) = [options.beamM(i) options.freeM(i) options.freeM(b)];
        if abs(scan.t(k)-r.t)<1e-8
            r.frame = frame;
            r.grid = grid;
            r.options = options;
            r.longest = i;
            r.bestStrip = b;
            bare = lab.racing.grid_corridor(grid,options.angle,0);
            method = ["longestBare"; "longest"; "corridor"];
            id = [i;i;b];
            r.summary = table(method,rad2deg(options.angle(id)),[0;margin;margin],...
                options.beamM(id),[bare.wallM(i);options.wallM([i;b])],...
                [bare.freeM(i);options.freeM([i;b])],...
                [bare.travelM(i);options.travelM([i;b])],...
                'VariableNames',{'method','angleDeg','marginM','beamM','wallM','freeM','travelM'});
        end
    end
    r.history = array2table([scan.t(select) score],...
        'VariableNames',{'t','longestRayM','longestStripM','bestStripM'});
    % Vary the envelope on the SAME grid. Then vary beam density on the
    % SAME initial frame of the independent map-free run in lesson 3.11.
    pad = (0:.01:.10)';
    widths = zeros(numel(pad),2);
    for k = 1:numel(pad)
        opt = lab.racing.grid_corridor(r.grid,r.options.angle,pad(k));
        widths(k,:) = [opt.travelM(r.longest) max(opt.travelM)];
    end
    r.sweep = array2table([pad widths],'VariableNames',{'marginM','longestTravelM','bestTravelM'});
    [~,firstLap] = lab.racing.explore_log(folder);
    density = zeros(3,5);
    for j = 1:3
        ids = 1:2^(3-j):numel(firstLap.angle);
        frame = struct('angle',firstLap.angle(ids),'range',firstLap.range(1,ids));
        [grid,options,i,b] = compare(frame,margin);
        density(j,:) = [numel(ids) nnz(grid.free) nnz(grid.occupied) options.beamM(i) options.freeM(b)];
    end
    r.sampling = array2table(density,'VariableNames',{'beams','freeCells','hitCells','longestRayM','bestStripM'});
    if nargout==0, disp(r.summary), disp(r.sampling), end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    fig = draw(r,visible);
end

function [grid,options,i,b] = compare(frame,margin)
    grid = lab.racing.grid_map([0 0 0],frame,.05,4,[-1 5 -4.5 4.5]);
    keep = abs(frame.angle)<=deg2rad(40);
    options = lab.racing.grid_corridor(grid,frame.angle(keep),margin);
    options.beamM = frame.range(keep)';
    [~,i] = max(options.beamM);
    [~,b] = max(options.freeM);
end

function fig = draw(r,visible)
    [fig,ax,c] = lesson_figure(visible,"3.10   How much of this gap can the car use?",...
        ["A   One scan at 17.20 s" "B   Longest ray, full car" "C   Test the whole strip"...
         "D   Same walls, different headings" "E   Vary the margin" "F   Same start, fewer beams"]);
    arm = r.p.lr+r.p.lidarX;
    a = ax(1);
    xy = lab.racing.scan_points(zeros(numel(r.frame.angle),3),r.frame.angle,...
        r.frame.range(:),[arm 0 0]);
    plot(a,[arm*ones(1,size(xy,1));xy(:,1)'],[zeros(1,size(xy,1));xy(:,2)'],...
        'Color',[.81 .86 .91],'LineWidth',.7,'HandleVisibility','off')
    plot(a,xy(:,1),xy(:,2),'.','Color',c(3,:),'MarkerSize',10)
    angle = r.options.angle(r.longest);
    tip = [arm 0]+r.options.beamM(r.longest)*[cos(angle) sin(angle)];
    plot(a,[arm tip(1)],[0 tip(2)],'Color',c(1,:),'LineWidth',1.7)
    plot(a,arm,0,'d','MarkerFaceColor','w','MarkerEdgeColor',c(2,:),'MarkerSize',7)
    viewBox(a,[-.6 5.2],[-3 1.6])
    key(a,["Hit" "Longest" "Laser"])

    choices = [r.longest r.bestStrip];
    for k = 1:2
        a = ax(1+k);
        g = r.grid;
        image(a,g.x,g.y,1+double(g.free)+2*double(g.occupied),'CDataMapping','direct');
        colormap(a,[.72 .77 .82;1 1 1;c(3,:)])
        set(a,'YDir','normal','YGrid','off')
        m = choices(k);
        angle = r.options.angle(m);
        rot = [cos(angle) sin(angle);-sin(angle) cos(angle)];
        w = r.p.width/2+r.margin;
        d = r.options.freeM(m);
        ell = r.p.length+2*r.margin;
        strip = [0 -w;d -w;d w;0 w;0 -w]*rot+[arm 0];
        body = [0 -w;ell -w;ell w;0 w;0 -w]*rot+[arm 0];
        plot(a,strip(:,1),strip(:,2),'-','Color',c(k,:),'LineWidth',2.2)
        plot(a,body(:,1),body(:,2),'--','Color',c(4,:),'LineWidth',1.5)
        plot(a,arm,0,'d','MarkerFaceColor','w','MarkerEdgeColor',c(3,:),'MarkerSize',6)
        title(a,[string(a.Title.String);compose("%.1f deg   /   %.2f m free",rad2deg(angle),d)])
        if k==1
            viewBox(a,[.18 1.26],[-.62 .18])
        else
            viewBox(a,[0 2.5],[-1.5 .35])
        end
        key(a,["Free strip" "One car" "Laser"])
    end

    a = ax(4);
    x = rad2deg(r.options.angle);
    plot(a,x,r.options.beamM,'-','Color',c(1,:),'LineWidth',1.6)
    plot(a,x,r.options.wallM,'--','Color',c(3,:),'LineWidth',1.6)
    plot(a,x,r.options.freeM,'-','Color',c(2,:),'LineWidth',1.6)
    xlabel(a,'Bearing (deg)'), ylabel(a,'Length (m)')
    key(a,["Ray" "Wall only" "Verified"])

    a = ax(5);
    plot(a,100*r.sweep.marginM,r.sweep.longestTravelM,'o-','LineWidth',1.5)
    plot(a,100*r.sweep.marginM,r.sweep.bestTravelM,'o-','LineWidth',1.5)
    xlabel(a,'Extra clearance per side (cm)'), ylabel(a,'Room to translate (m)')
    key(a,["Longest ray" "Best strip"])

    a = ax(6);
    bars = bar(a,[r.sampling.longestRayM r.sampling.bestStripM]);
    bars(1).FaceColor = c(1,:); bars(2).FaceColor = c(2,:);
    set(a,'XTick',1:3,'XTickLabel',string(r.sampling.beams))
    xlabel(a,'Beams in scan'), ylabel(a,'Length (m)')
    key(a,["Longest ray" "Best strip"])
end

function viewBox(a,x,y)
    axis(a,'equal')
    xlim(a,x), ylim(a,y)
    xlabel(a,'Forward (m)'), ylabel(a,'Left (m)')
end

function key(a,labels)
    legend(a,labels,'Orientation','horizontal','Location','southoutside','Box','off')
end
