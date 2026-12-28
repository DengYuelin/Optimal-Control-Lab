function scan = map_scan(world,q)
    % MAP_SCAN   Static lidar return from the launch-frame occupancy grid.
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
    [ny,nx] = size(world.occupied);
    while ~isempty(ids)
        [t,axisId] = min(next(ids,:),[],2);
        which = ids+(axisId-1)*numel(theta);
        cellXY(which) = cellXY(which)+step(which);
        next(which) = next(which)+stride(which);
        ij = cellXY(ids,:);
        inside = all(ij>=0 & ij<[nx ny],2);
        hit = false(size(ids));
        hit(inside) = world.occupied(1+ij(inside,2)+ny*ij(inside,1));
        range(ids(hit)) = t(hit)+1e-6;
        ids = ids(inside & ~hit & t<6);
    end
    scan.range = range';
end
