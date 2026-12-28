function scene = detour_scene(block)
    % DETOUR_SCENE   One new lidar scan on the map from the first lap.
    % A thin temporary barrier spans part or all of the RCA2 hairpin.
    % The planner only sees grid, never the simulator's truth or dimensions.
    arguments
        block (1,1) string {mustBeMember(block,["open","half","full"])} = "half"
    end
    road = lab.racing.learned_track();
    [~,line] = lab.racing.lap_plan(road.geom,.75);
    [~,begin] = min(vecnorm(line-[-1.87 5.75],2,2));
    [~,finish] = min(vecnorm(line-[-1.96 2.77],2,2));
    scene.start = pose(line,begin);
    scene.goal = pose(line,finish);
    scene.base = line(begin:finish,:);
    scene.after = line(finish+1:finish+10,:);
    scene.margin = road.margin;
    scene.block = block;
    map = road.grid;
    % Only the simulator knows the new object. Use all 1080 nominal rays.
    world = map;
    if block~="open"
        edge = .65;
        if block=="full", edge = 2; end
        barrier = map.x>=-.85 & map.x<edge & map.y'>=4.15 & map.y'<4.25;
        world.occupied(barrier) = true;
        world.free(barrier) = false;
    end
    scene.scan = observe(world,scene.start);
    % Keep the local window fixed. A newly observed hit immediately blocks
    % its cell, and neither old walls nor unknown cells can be cleared here.
    ix = map.x>=-3.6 & map.x<2.3;
    iy = map.y>=1.35 & map.y<7.35;
    grid = crop(map,ix,iy);
    bounds = [grid.x([1 end]) grid.y([1 end])]+grid.cell*[-1 1 -1 1]/2;
    obs = lab.racing.grid_map(scene.start,scene.scan,grid.cell,6,bounds);
    scene.new = obs.occupied & grid.free;
    grid.free = grid.free & ~obs.occupied;
    grid.occupied = grid.occupied | obs.occupied;
    scene.grid = grid;
    scene.truth = crop(world,ix,iy); % withheld from search and validation
    scene.goalM = .10;
    scene.goalRad = deg2rad(10);
end

function q = pose(xy,k)
    v = xy(k+1,:)-xy(k-1,:);
    q = [xy(k,:) atan2(v(2),v(1))];
end

function g = crop(map,ix,iy)
    g.cell = map.cell;
    g.x = map.x(ix);
    g.y = map.y(iy);
    g.origin = [g.x(1) g.y(1)]-g.cell/2;
    g.free = map.free(iy,ix);
    g.occupied = map.occupied(iy,ix);
end

function scan = observe(world,q)
    % Visit cells in exact ray-crossing order. Move 1 micrometre inside a
    % hit cell to remove grid-line rounding ambiguity when writing it back.
    p = lab.racing.sim1_parameters();
    scan.angle = linspace(-2.35,2.35,1080)';
    theta = scan.angle+q(3);
    dir = [cos(theta) sin(theta)];
    scanner = q(1:2)+(p.lr+p.lidarX)*[cos(q(3)) sin(q(3))];
    origin = (scanner-world.origin)/world.cell;
    cellXY = repmat(floor(origin),numel(theta),1);
    step = sign(dir);
    stride = world.cell./max(abs(dir),eps);
    next = abs(cellXY+(dir>0)-origin).*stride;
    range = 7*ones(numel(theta),1);
    ids = (1:numel(theta))';
    while ~isempty(ids)
        [t,axisId] = min(next(ids,:),[],2);
        which = ids+(axisId-1)*numel(theta);
        cellXY(which) = cellXY(which)+step(which);
        next(which) = next(which)+stride(which);
        ij = cellXY(ids,:);
        hit = world.occupied(1+ij(:,2)+ij(:,1)*size(world.occupied,1));
        range(ids(hit)) = t(hit)+1e-6;
        ids = ids(~hit & t<6);
    end
    scan.range = range';
end
