function [r,fig] = chapter3_12(visible,folder,gyroBias)
    % CHAPTER3_12   Build the first map by matching each scan to past keyframes.
    % r = chapter3_12(false); disp(r.summary); disp(r.revisit)
    % clean = chapter3_12(false,'',0);  % remove the added gyro bias
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = ''; end
    if nargin<3, gyroBias = .01; end
    [z,scan,truth] = lab.racing.explore_log(folder);
    r = lab.racing.slam_frontend(z,scan,gyroBias);
    r.lesson = 12;
    p = lab.racing.sim1_parameters();
    r.mapMount = [p.lr+p.lidarX 0 0];
    sub = struct('angle',scan.angle,'range',scan.range(r.key,:));
    % Replay identical scans. Hold keyframe times fixed across both maps.
    r.odomMap = lab.racing.grid_map(r.odom(r.key,:),sub,.05,r.rangeM);
    r.map = lab.racing.grid_map(r.pose(r.key,:),sub,.05,r.rangeM);

    % Scoring only. Remove the single initial pose, never best-fit the path.
    r.reference = truth{1:4:end,["xR","yR","psi"]};
    r.reference(:,3) = unwrap(r.reference(:,3));
    c = cos(r.reference(1,3));
    s = sin(r.reference(1,3));
    r.reference = r.reference-r.reference(1,:);
    r.reference(:,1:2) = r.reference(:,1:2)*[c -s;s c];
    paths = cat(3,r.odom,r.pose);
    e = paths-r.reference;
    r.errorM = squeeze(hypot(e(:,1,:),e(:,2,:)));
    r.errorRad = squeeze(atan2(sin(e(:,3,:)),cos(e(:,3,:))));
    % Same ray endpoints, same noise, different placement poses. Beams
    % farther than the mapping cutoff supply no occupied-cell evidence.
    r.rays = cell(numel(r.key),3);
    sums = zeros(1,2);
    count = 0;
    for j = 1:numel(r.key)
        k = r.key(j);
        rho = sub.range(j,:)';
        use = rho<=r.rangeM;
        for i = 1:3
            if i==3
                pose = r.reference(k,:);
            else
                pose = paths(k,:,i);
            end
            r.rays{j,i} = lab.racing.scan_points(repmat(pose,nnz(use),1),...
                scan.angle(use),rho(use),r.mapMount);
        end
        for i = 1:2
            sums(i) = sums(i)+sum((r.rays{j,i}-r.rays{j,3}).^2,'all');
        end
        count = count+nnz(use);
    end
    r.endpointCount = count;
    rmsCol = @(v) sqrt(mean(v(2:end,:).^2,1))';
    r.summary = table(["odometry";"submap"],100*rmsCol(r.errorM),...
        rad2deg(rmsCol(r.errorRad)),100*r.errorM(end,:)',100*sqrt(sums'/count),...
        'VariableNames',{'method','positionCm','yawDeg','endCm','endpointCm'});
    % Select a repeat view for the figure *after* completing both maps.
    % Seeing this scoring-only row does not trigger a loop closure.
    candidates = find(r.key>numel(r.t)/2);
    assert(~isempty(candidates),'lab:Revisit','A complete exploration tape is required.')
    d = vecnorm(r.reference(r.key(candidates),1:2),2,2);
    [~,idx] = min(d);
    jj = candidates(idx);
    k = r.key(jj);
    r.revisit = table(k,r.t(k),r.anchor(k),norm(r.reference(k,1:2)),...
        r.errorM(k,1),r.errorM(k,2),'VariableNames',...
        {'frame','time','lastTarget','trueStartDistanceM','odometryErrorM','submapErrorM'});
    r.revisitKey = jj;
    if nargout==0, disp(r.summary), disp(r.revisit), end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    fig = draw(r,visible);
end

function fig = draw(r,visible)
    [fig,ax,c] = lesson_figure(visible,"3.12   Building a map without a reference track",...
        ["A   Wheel + gyro" "B   Scan to local submap" "C   Rear-axle error" ...
         "D   Return with odometry" "E   Return with matching" "F   Fit to prior keyframes"]);
    p = [r.odom;r.pose];
    lower = min(p,[],1)-3;
    upper = max(p,[],1)+3;
    for i = 1:2
        if i==1
            grid = r.odomMap; path = r.odom;
        else
            grid = r.map; path = r.pose;
        end
        a = ax(i);
        imagesc(a,grid.x,grid.y,double(grid.free)+2*double(grid.occupied))
        colormap(a,[.87 .90 .93;1 1 1;c(3,:)])
        set(a,'YDir','normal','YGrid','off','Color',[.87 .90 .93])
        plot(a,path(:,1),path(:,2),'Color',c(i,:),'LineWidth',1.25)
        plot(a,0,0,'o','MarkerEdgeColor',c(3,:),'MarkerFaceColor','w','MarkerSize',6)
        axis(a,'equal')
        xlim(a,[lower(1) upper(1)]), ylim(a,[lower(2) upper(2)])
        xlabel(a,'Start frame x (m)'), ylabel(a,'Start frame y (m)')
        plot(ax(3),r.t,100*r.errorM(:,i),'Color',c(i,:),'LineWidth',1.6)
        a = ax(i+3);
        first = vertcat(r.rays{1:4,i});
        later = max(1,r.revisitKey-3):r.revisitKey;
        last = vertcat(r.rays{later,i});
        plot(a,first(:,1),first(:,2),'.','Color',c(3,:),'MarkerSize',6)
        plot(a,last(:,1),last(:,2),'.','Color',c(i,:),'MarkerSize',5)
        axis(a,'equal')
        xlim(a,[-3 7.5]), ylim(a,[-2.5 6.5])
        xlabel(a,'Start frame x (m)'), ylabel(a,'Start frame y (m)')
        labels(a,["First four" "Return"])
    end
    xline(ax(3),r.revisit.time,':','Return','HandleVisibility','off')
    ylim(ax(3),[0 105*max(r.errorM,[],'all')])
    ylabel(ax(3),'Position error (cm)')
    labels(ax(3),["Odometry" "Submap"])
    plot(ax(6),r.t,100*r.fitM,'Color',c(4,:),'LineWidth',1.1)
    plot(ax(6),r.t(r.key),100*r.fitM(r.key),'.','Color',c(2,:),'MarkerSize',7)
    labels(ax(6),["Point to line" "Keyframe"])
    ylabel(ax(6),'Local RMS residual (cm)')
    for a = ax([3 6]), xlim(a,[0 r.t(end)]), xlabel(a,'Simulation time (s)'), end
end

function labels(ax,names)
    legend(ax,names,'Location','southoutside','Box','off','Orientation','horizontal')
end
