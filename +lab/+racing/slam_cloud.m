function target = slam_cloud(xy,indexed)
    % SLAM_CLOUD   Fit local lines to endpoints in a shared coordinate frame.
    % One scan uses a 0.32 m neighbourhood. Aggregated maps use 0.18 m and
    % the spatial index shared by lessons 3.8, 3.12 and 3.13.
    if nargin<2, indexed = true; end
    p = lab.racing.sim1_parameters();
    target = struct;
    if indexed && ~isempty(xy)
        target = buckets(xy);
        radius = .18;
    else
        radius = .32;
    end
    target.xy = xy;
    idx = lab.racing.icp_candidates(target,xy);
    % Fit a line to neighbours of each sample. The principal direction
    % of the centred second moment is the tangent, rotated by pi/2 below.
    x = xy(:,1);
    y = xy(:,2);
    dx = reshape(x(max(idx,1)),size(idx))-x;
    dy = reshape(y(max(idx,1)),size(idx))-y;
    mask = idx>0 & dx.^2+dy.^2<radius^2;
    count = sum(mask,2);
    dx(~mask) = 0;
    dy(~mask) = 0;
    mx = sum(dx,2)./count;
    my = sum(dy,2)./count;
    a = sum(dx.^2,2)./count-mx.^2;
    b = sum(dx.*dy,2)./count-mx.*my;
    c = sum(dy.^2,2)./count-my.^2;
    theta = .5*atan2(2*b,a-c);
    target.center = xy+[mx my];
    target.normal = [-sin(theta) cos(theta)];
    target.valid = count>=3 & hypot(a-c,2*b)>.75*(a+c);
    target.mount = [p.lr+p.lidarX 0 0];
end

function target = buckets(xy)
    % A 3 x 3 neighbourhood covers the complete 0.32 m search radius.
    target.side = .4;
    target.origin = min(xy,[],1)-1.5*target.side;
    cellId = floor((xy-target.origin)/target.side)+1;
    target.extent = max(cellId,[],1)+1;
    [ox,oy] = meshgrid(-1:1);
    width = target.extent(1);
    id = cellId(:,1)+width*(cellId(:,2)-1)+(ox(:)'+width*oy(:)');
    [sorted,order] = sort(id(:));
    ray = mod(order-1,size(xy,1))+1;
    n = accumarray(sorted,1);
    before = cumsum(n)-n;
    column = (1:numel(sorted))'-before(sorted);
    target.lookup = zeros(prod(target.extent),max(column));
    target.lookup(sub2ind(size(target.lookup),sorted,column)) = ray;
end
