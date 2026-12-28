function [region,holes] = track_region(grid,start,radius)
    % TRACK_REGION   4-connected free component containing the launch point.
    % Keep a centre iff every grid centre strictly inside radius is free.
    arguments
        grid (1,1) struct
        start (1,2) double {mustBeFinite,mustBeReal}
        radius (1,1) double {mustBeNonnegative,mustBeFinite}
    end
    free = grid.free;
    [height,width] = size(free);
    if radius>0
        r = radius/grid.cell;
        [x,y] = meshgrid(-ceil(r):ceil(r));
        disk = x.^2+y.^2<r^2;
        free = conv2(double(free),double(disk),'same')>nnz(disk)-.5;
    end
    ij = 1+floor((start-grid.origin)/grid.cell);
    assert(all(ij>=1) && all(ij<=[width height]) && free(ij(2),ij(1)),...
        'lab:LoopStart','Starting point outside drivable area.')
    % A nonfree rim makes the four linear offsets safe on boundary cells.
    pending = false(height+2,width+2);
    pending(2:end-1,2:end-1) = free;
    row = height+2;
    delta = [-1 1 -row row];
    front = ij(2)+1+row*ij(1);
    pending(front) = false;
    while ~isempty(front)
        neighbours = front(:)+delta;
        front = unique(neighbours(pending(neighbours)));
        pending(front) = false;
    end
    region = free & ~pending(2:end-1,2:end-1);
    if nargout<2, return; end
    % Euler characteristic of a connected pixel-centre grid. Each filled
    % square removes a trivial cycle from the 4-neighbour graph.
    across = region(:,2:end) & region(:,1:end-1);
    up = region(2:end,:) & region(1:end-1,:);
    squares = across(2:end,:) & across(1:end-1,:);
    holes = 1-nnz(region)+nnz(across)+nnz(up)-nnz(squares);
end
