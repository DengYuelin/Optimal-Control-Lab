function gap = body_gap(grid,pose,margin,horizon)
    % BODY_GAP   Signed separating-axis clearance from expanded body to nonfree cells.
    % Each row [xR yR psi] is the rear axle pose. A positive value is a
    % lower bound (m) capped at horizon. Use horizon=0 for sign only.
    arguments
        grid (1,1) struct
        pose (:,3) double {mustBeReal,mustBeFinite}
        margin (1,1) double {mustBeNonnegative,mustBeFinite} = 0
        horizon (1,1) double {mustBeNonnegative,mustBeFinite} = .5
    end
    p = lab.racing.sim1_parameters();
    h = grid.cell;
    l = p.length/2+margin;
    w = p.width/2+margin;
    c = cos(pose(:,3));
    b = sin(pose(:,3));
    centre = (pose(:,1:2)+p.lr*[c b]-grid.origin)/h;
    [rows,cols] = size(grid.free);
    % A cell outside this square is separated along a world axis.
    cap = max(horizon,1e-9);
    radius = ceil((hypot(l,w)+cap)/h+.5);
    [dx,dy] = meshgrid(-radius:radius);
    gap = repmat(cap,size(pose,1),1);
    batch = max(1,floor(3e5/numel(dx)));
    for first = 1:batch:size(pose,1)
        id = (first:min(first+batch-1,size(pose,1)))';
        x = floor(centre(id,1))+dx(:)';
        y = floor(centre(id,2))+dy(:)';
        inside = x>=0 & x<cols & y>=0 & y<rows;
        cellId = 1+y+rows*x;
        cellId(~inside) = 1;
        [k,j] = find(~inside | ~grid.free(cellId));
        if isempty(k), continue; end
        k = k(:);
        j = j(:);
        m = id(k);
        a = c(m);
        d = b(m);
        u = (dx(j)+.5-mod(centre(m,1),1))*h;
        v = (dy(j)+.5-mod(centre(m,2),1))*h;
        % Same four unit normals as hitWall. Retain separation, not just hit.
        pad = (abs(a)+abs(d))*(h/2);
        world = max(abs(u)-l*abs(a)-w*abs(d),abs(v)-l*abs(d)-w*abs(a))-h/2;
        body = max(abs(u.*a+v.*d)-l,abs(v.*a-u.*d)-w)-pad;
        gap(id) = min(cap,accumarray(k,max(world,body),[numel(id) 1],@min,cap));
    end
end
