function out = grid_corridor(grid,angle,margin)
    % GRID_CORRIDOR   How far can a straight, full-width strip be verified?
    % Angles in the current rear-axle frame. Each strip starts at the laser.
    % This is a static width probe, not a plan for steering into the strip.
    arguments
        grid (1,1) struct
        angle (:,1) double {mustBeReal,mustBeFinite}
        margin (1,1) double {mustBeReal,mustBeFinite,mustBeNonnegative} = .05
    end
    p = lab.racing.sim1_parameters();
    arm = p.lr+p.lidarX;
    h = grid.cell/2;
    w = p.width/2+margin;
    ell = p.length+2*margin;
    % Keep every occupied cell. For unknown space only its boundary with
    % observed free space can be the first obstruction. Include the map rim.
    free = false(size(grid.free)+2);
    free(2:end-1,2:end-1) = grid.free;
    occupied = false(size(free));
    occupied(2:end-1,2:end-1) = grid.occupied;
    ix = floor(([arm 0]-grid.origin)/grid.cell)+2;
    assert(all(ix>=2 & ix<fliplr(size(free))),'lab:GridOrigin',...
        'Include the lidar origin inside the local grid.')
    edge = ~free & ~occupied & conv2(double(free),ones(3),'same')>0;
    [iy,ixCell] = find(edge | occupied);
    xy = grid.origin+[ixCell-1.5 iy-1.5]*grid.cell-[arm 0];
    isWall = occupied(sub2ind(size(free),iy,ixCell));
    c = cos(angle)';
    s = sin(angle)';
    a = xy(:,1)*c+xy(:,2)*s;
    b = -xy(:,1)*s+xy(:,2)*c;
    pad = h*(abs(c)+abs(s));
    % Same four separating axes as hitWall. For a strip [0,d] x [-w,w],
    % solve the overlap inequalities for the first length d at contact.
    entry = max(0,a-pad);
    entry(a+pad<0 | abs(b)>w+pad) = Inf;
    entry = max(entry,axisEntry(xy(:,1),c,w*abs(s)+h));
    entry = max(entry,axisEntry(xy(:,2),s,w*abs(c)+h));
    cap = grid.maxRange*ones(1,numel(angle));
    wallM = min([cap;entry(isWall,:)],[],1)';
    freeM = min([cap;entry],[],1)';
    if ~free(ix(2),ix(1)), freeM(:) = 0; end
    travelM = max(0,freeM-ell);
    out = table(angle,wallM,freeM,travelM);
end

function d = axisEntry(x,v,pad)
    % The projection on a grid axis moves only toward sign(v).
    d = (x*sign(v)-pad)./max(abs(v),eps);
    d(x*sign(v)<-pad | (abs(v)<eps & abs(x)>pad)) = Inf;
end
