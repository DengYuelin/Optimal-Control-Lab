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
    scene.scan = lab.racing.map_scan(world,scene.start);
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
