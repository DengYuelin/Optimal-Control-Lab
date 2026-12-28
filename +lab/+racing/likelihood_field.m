function field = likelihood_field()
    % LIKELIHOOD_FIELD   Known RCA2 grid, distances to occupied boundary cells.
    p = lab.racing.scenario();
    field.cell = p.cell;
    field.origin = p.origin;
    field.arm = p.lr+p.lidarX;
    field.cap = .30;
    % Same metric as localization.py. A boundary cell has a free neighbour.
    edge = p.wall & conv2(double(~p.wall),[0 1 0;1 0 1;0 1 0],'same')>0;
    [y,x] = find(edge);
    [h,w] = size(edge);
    d = field.cap*ones(h,w);
    radius = ceil(field.cap/p.cell);
    for i = -radius:radius
        for j = -radius:radius
            near = hypot(i,j)*p.cell;
            if near>=field.cap, continue; end
            keep = y+i>0 & y+i<=h & x+j>0 & x+j<=w;
            k = y(keep)+i+h*(x(keep)+j-1);
            d(k) = min(near,d(k));
        end
    end
    field.distance = d;
    % Broad initial support, no route table or known direction of travel.
    [r,c] = find(~p.wall(3:6:end,3:6:end));
    xy = p.origin+p.cell*([c r]*6-3.5);
    headings = (-24:23)'*pi/24;
    field.grid = [repmat(xy,numel(headings),1) repelem(headings,size(xy,1))];
end
