function target = icp_map(angle,range)
    % ICP_MAP   Wall tangent estimates from the RCA2 map or one previous scan.
    % target = lab.racing.icp_map()            % fixed world coordinates
    % target = lab.racing.icp_map(angle,rho)  % previous rear-axle coordinates
    if nargin==0
        p = lab.racing.scenario();
        % Midpoints of occupied/free cell edges, as in lesson 3.2.
        [iy,ix] = find(diff(p.wall,1,2));
        [jy,jx] = find(diff(p.wall,1,1));
        xy = p.origin+p.cell*[ix iy-.5;jx-.5 jy];
        target = buckets(xy);
        idx = lab.racing.icp_candidates(target,xy);
        radius = .18;
    else
        p = lab.racing.sim1_parameters();
        assert(numel(angle)==numel(range),'lab:Scan','Use one range per bearing.')
        angle = angle(:);
        range = range(:);
        keep = isfinite(angle) & range>0 & range<30;
        xy = lab.racing.scan_points(zeros(nnz(keep),3),angle(keep),range(keep),...
            [p.lr+p.lidarX 0 0]);
        target = struct;
        target.xy = xy;
        idx = lab.racing.icp_candidates(target,xy);
        radius = .32;
    end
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
    target.xy = xy;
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
