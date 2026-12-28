function loss = scan_cost(field,pose,angle,range)
    % SCAN_COST   Mean squared capped wall distance for every hypothesized pose.
    angle = angle(:)';
    range = range(:)';
    assert(numel(range)==numel(angle) && ~isempty(range) && all(isfinite(angle)) && ...
        all(isfinite(range) & range>0),'lab:Scan','Invalid bearing or range.')
    bx = field.arm+range.*cos(angle);
    by = range.*sin(angle);
    [h,w] = size(field.distance);
    loss = zeros(size(pose,1),1);
    for first = 1:12000:size(pose,1)
        k = first:min(first+11999,size(pose,1));
        c = cos(pose(k,3));
        s = sin(pose(k,3));
        x = floor((pose(k,1)+c.*bx-s.*by-field.origin(1))/field.cell)+1;
        y = floor((pose(k,2)+s.*bx+c.*by-field.origin(2))/field.cell)+1;
        outside = x<1 | x>w | y<1 | y>h;
        id = y+(x-1)*h;
        id(outside) = 1;
        d = field.distance(id);
        d(outside) = field.cap;
        loss(k) = mean(d.^2,2);
    end
end
