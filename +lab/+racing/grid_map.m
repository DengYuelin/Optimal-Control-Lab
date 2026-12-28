function grid = grid_map(poses,scan,resolution,maxRange,bounds)
    % GRID_MAP   Integrate time-ordered lidar rays into a log-odds occupancy grid.
    % poses: one rear-axle [xR yR psi] per scan. scan.angle: bearings (rad),
    % scan.range: frames x beams (m). bounds = [xmin xmax ymin ymax] (m).
    % Ignore invalid ranges. Beyond maxRange only carve free cells to the cutoff.
    arguments
        poses (:,3) double {mustBeReal,mustBeFinite}
        scan (1,1) struct
        resolution (1,1) double {mustBeFinite,mustBePositive} = .05
        maxRange (1,1) double {mustBeFinite,mustBePositive} = 6
        bounds (1,:) double {mustBeReal,mustBeFinite} = []
    end
    angle = scan.angle(:);
    assert(~isempty(poses) && ~isempty(angle) && all(isfinite(angle)) && ...
        isequal(size(scan.range),[size(poses,1) numel(angle)]),...
        'lab:GridScan','Each pose must have one scan with one range per bearing.')
    p = lab.racing.sim1_parameters();
    arm = p.lr+p.lidarX;
    laser = poses(:,1:2)+arm*[cos(poses(:,3)) sin(poses(:,3))];
    if isempty(bounds)
        lo = resolution*floor((min(laser,[],1)-maxRange)/resolution);
        hi = resolution*ceil((max(laser,[],1)+maxRange)/resolution);
    else
        assert(numel(bounds)==4 && all(bounds([2 4])>bounds([1 3])),...
            'lab:GridBounds','Expected [xmin xmax ymin ymax] with positive extents.')
        lo = bounds([1 3]);
        hi = bounds([2 4]);
    end
    count = ceil((hi-lo)/resolution-1e-10);
    grid.origin = lo;
    grid.cell = resolution;
    grid.x = lo(1)+((1:count(1))-.5)*resolution;
    grid.y = lo(2)+((1:count(2))-.5)*resolution;
    grid.maxRange = maxRange;
    grid.hit = log(.7/.3);
    grid.miss = log(.4/.6);
    odds = zeros(count(2),count(1));
    offsets = 0:ceil(maxRange/resolution);
    for j = 1:size(poses,1)
        rho = scan.range(j,:)';
        live = isfinite(rho) & rho>0;
        if ~any(live), continue; end
        range = rho(live);
        lengthInCells = min(maxRange,range)/resolution;
        yaw = poses(j,3)+angle(live);
        dx = cos(yaw);
        dy = sin(yaw);
        start = (laser(j,:)-lo)/resolution;
        stop = start+lengthInCells.*[dx dy];

        % Entered cells at all vertical and horizontal grid-line crossings.
        [x1,y1] = crossings(start(1),start(2),dx,dy,lengthInCells,offsets);
        [y2,x2] = crossings(start(2),start(1),dy,dx,lengthInCells,offsets);
        crossed = [floor(start); x1 y1; x2 y2; floor(stop)];
        traversed = indices(crossed,count);
        hits = indices(floor(stop(range<=maxRange,:)),count);
        % Repeated indices read the SAME prior, so each cell gets one vote
        % per frame. An observed endpoint wins over crossing rays.
        prior = odds(hits);
        odds(traversed) = max(-4,odds(traversed)+grid.miss);
        odds(hits) = min(4,prior+grid.hit);
    end
    grid.logOdds = odds;
    grid.free = odds<0;
    grid.occupied = odds>0;
end

function [x,y] = crossings(a,b,da,db,limit,offsets)
    % Zero-based cell indices. At a corner enter the diagonal cell only.
    fraction = a-floor(a);
    first = fraction*ones(size(da));
    first(da>0) = 1-fraction;
    distance = (first+offsets)./max(abs(da),eps);
    [beam,step] = find(distance<limit & abs(da)>eps);
    beam = beam(:);
    step = step(:);
    x = floor(a)+sign(da(beam)).*step;
    t = (first(beam)+step-1)./abs(da(beam));
    y = floor(b+(t+1e-10).*db(beam));
end

function id = indices(xy,count)
    valid = all(xy>=0 & xy<count,2);
    id = 1+xy(valid,2)+count(2)*xy(valid,1);
end
