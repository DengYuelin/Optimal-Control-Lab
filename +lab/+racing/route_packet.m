function packet = route_packet(xy,grid,closed,cap,mu,geometry)
    % ROUTE_PACKET   Make an opt_at-compatible reference with explicit lifetime.
    % Use unique vertices for a lap. For open arcs geometry=[yaw kappa]
    % may supply the heading and curvature of the underlying motion primitive.
    arguments
        xy (:,2) double {mustBeReal,mustBeFinite}
        grid (1,1) struct
        closed (1,1) logical
        cap (1,1) double {mustBePositive,mustBeFinite}
        mu (1,1) double {mustBePositive,mustBeFinite} = .75
        geometry (:,2) double {mustBeReal,mustBeFinite} = zeros(0,2)
    end
    n = size(xy,1);
    assert(n>=3,'lab:RouteSize','Need at least three samples.')
    edge = diff(xy);
    if closed, edge = [edge;xy(1,:)-xy(end,:)]; end
    ds = vecnorm(edge,2,2);
    assert(all(ds>1e-6),'lab:RouteStep','Repeated point or duplicated closing row.')
    if isempty(geometry)
        h = atan2(edge(:,2),edge(:,1));
        if closed
            prev = [h(end);h(1:end-1)];
            turn = atan2(sin(h-prev),cos(h-prev));
            den = ds+circshift(ds,1);
            yaw = h-turn.*ds./den;
            kappa = 2*turn./den;
        else
            h = unwrap(h);
            turn = diff(h);
            den = ds(1:end-1)+ds(2:end);
            yaw = [h(1);h(1:end-1)+turn.*ds(1:end-1)./den;h(end)];
            kappa = [0;2*turn./den;0];
        end
    else
        assert(size(geometry,1)==n,'lab:RouteSize','One angle and curvature per vertex.')
        yaw = geometry(:,1);
        kappa = geometry(:,2);
    end
    p = lab.racing.sim1_parameters();
    speed = lab.racing.speed_envelope(ds,kappa,mu,cap,.76,closed);
    normal = [-sin(yaw) cos(yaw)];
    left = widthToGrid(grid,xy,normal);
    right = widthToGrid(grid,xy,-normal);
    data = [xy yaw kappa left right zeros(n,2) speed.v atan(p.L*kappa)];
    if closed, data = [data;data(1,:)]; end
    packet.rows = [[0;cumsum(ds)] data];
    packet.closed = closed;
    packet.mapId = 1;
    packet.version = 1;
    packet.direction = 1;
    packet.issued = 0;
    packet.until = 100; % seconds since the beginning of this trial
    packet.mu = mu;
    packet.cap = cap;
end

function dist = widthToGrid(grid,xy,dir)
    % March each normal through grid boundaries. Unknown and outside count
    % as blocked, even if the scanner never observed a wall in this direction.
    h = grid.cell;
    start = (xy-grid.origin)/h;
    ij = floor(start);
    [ny,nx] = size(grid.free);
    n = size(xy,1);
    dist = zeros(n,1);
    step = sign(dir);
    stride = h./abs(dir);
    t = abs(ij+(dir>0)-start).*stride;
    t(dir==0) = Inf;
    ids = (1:n)';
    while ~isempty(ids)
        pos = ij(ids,:);
        in = all(pos>=0 & pos<[nx ny],2);
        ids = ids(in);
        idx = 1+pos(in,2)+ny*pos(in,1);
        ids = ids(grid.free(idx));
        if isempty(ids), break; end
        [d,axis] = min(t(ids,:),[],2);
        dist(ids) = d;
        j = ids+n*(axis-1);
        ij(j) = ij(j)+step(j);
        t(j) = t(j)+stride(j);
    end
end
