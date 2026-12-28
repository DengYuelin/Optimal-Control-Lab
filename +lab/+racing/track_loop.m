function [geom,cycle] = track_loop(grid,start,heading,skeleton)
    % TRACK_LOOP   Extract one cycle and measure its widths on the original grid.
    % Cell (row,column) centres use increasing y and x. Seed is in metres.
    wall = ~grid.free;
    cellSize = grid.cell;
    origin = grid.origin;
    assert(isequal(size(wall),size(skeleton)) && ~any(wall(skeleton)),...
        'lab:Skeleton','The skeleton must lie in observed free space.')
    pixels = singleLoop(skeleton);
    cycle = false(size(wall));
    cycle(pixels) = true;
    [iy,ix] = ind2sub(size(wall),pixels);
    points = origin+cellSize*([ix iy]-.5);

    % Orient the loop using only the start pose. Smooth before measuring
    % widths so that the normals do not follow pixel stair steps.
    xy = resampleClosed(points);
    xy = smoothClosed(xy,.40);
    [~,i] = min(sum((xy-start).^2,2));
    if dot(xy(mod(i,size(xy,1))+1,:)-xy(i,:),[cos(heading) sin(heading)])<0
        xy = flipud(xy);
    end
    xy = smoothClosed(resampleClosed(xy),.70);
    % Project the start grid onto the continuous loop, then sample a
    % whole number of uniform intervals, without duplicating the seam.
    chord = circshift(xy,-1)-xy;
    frac = max(0,min(1,sum((start-xy).*chord,2)./sum(chord.^2,2)));
    foot = xy+frac.*chord;
    [~,i] = min(sum((foot-start).^2,2));
    xy = [foot(i,:);xy(i+1:end,:);xy(1:i,:)];
    xy = resampleClosed(xy);
    [left,right] = widths(xy,wall,origin,cellSize);
    geom = [xy left right];
end

function pixels = singleLoop(skeleton)
    % Use diagonal edges only when no cardinal neighbour already connects
    % the same two pixels. This removes spurious triangles at stair steps.
    sk = find(skeleton);
    id = zeros(size(skeleton));
    id(sk) = 1:numel(sk);
    h = size(skeleton,1);
    assert(~any(skeleton([1 end],:),'all') && ~any(skeleton(:,[1 end]),'all'),...
        'RCA2 loop must be strictly inside the image.')
    links = cell(1,4);
    dirs = [1 h h-1 h+1];
    for i = 1:4
        step = dirs(i);
        valid = skeleton(sk+step);
        if i>2, valid = valid & ~skeleton(sk+h) & ~skeleton(sk+step-h); end
        links{i} = [id(sk(valid)) id(sk(valid)+step)];
    end
    edges = vertcat(links{:});
    assert(~isempty(edges),'lab:LoopShape','No connected skeleton.')
    G = graph(edges(:,1),edges(:,2),[],numel(sk));
    G.Nodes.pixel = sk;
    while any(degree(G)<2)
        G = rmnode(G,find(degree(G)<2));
    end
    assert(numnodes(G)>3 && all(degree(G)==2) && max(conncomp(G))==1,...
        'lab:LoopShape','Expected one loop after pruning dead ends.')
    pixels = G.Nodes.pixel(dfsearch(G,1));
end

function xy = resampleClosed(xy)
    xy = [xy;xy(1,:)];
    s = [0;cumsum(vecnorm(diff(xy),2,2))];
    keep = [true;diff(s)>1e-10];
    count = round(s(end)/.10);
    xy = interp1(s(keep),xy(keep,:),s(end)*(0:count-1)'/count);
end

function out = smoothClosed(xy,sigma)
    % Gaussian smoothing with periodic indexing. The mean spacing is 0.1 m.
    radius = ceil(3*sigma/.10);
    weights = exp(-.5*((-radius:radius)'*.10/sigma).^2);
    wrap = [xy(end-radius+1:end,:);xy;xy(1:radius,:)];
    out = conv2(wrap,weights/sum(weights),'valid');
end

function [left,right] = widths(xy,wall,origin,h)
    chord = circshift(xy,-1)-circshift(xy,1);
    n = [-chord(:,2) chord(:,1)]./vecnorm(chord,2,2);
    left = ray(n);
    right = ray(-n);

    function dist = ray(direction)
        % Visit exact pixel crossings, including long rays at a hairpin.
        dist = zeros(size(xy,1),1);
        for i = 1:size(xy,1)
            uv = (xy(i,:)-origin)/h;
            index = floor(uv);
            v = direction(i,:);
            stride = sign(v);
            increment = h./abs(v);
            boundary = (index+(v>0)-uv).*h./v;
            boundary(v==0) = inf;
            while all(index>=0) && index(1)<size(wall,2) && index(2)<size(wall,1) && ...
                    ~wall(index(2)+1,index(1)+1)
                [dist(i),j] = min(boundary);
                index(j) = index(j)+stride(j);
                boundary(j) = boundary(j)+increment(j);
            end
        end
        assert(all(dist>0),'Ray must start in free space.')
    end
end
