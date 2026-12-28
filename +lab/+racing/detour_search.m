function d = detour_search(scene,method,seconds)
    % DETOUR_SEARCH   Grid and Hybrid A* on the same local lidar snapshot.
    % Start and goal are rear poses. Only the measured grid enters the search.
    arguments
        scene (1,1) struct
        method (1,1) string {mustBeMember(method,["astar","hybrid"])} = "astar"
        seconds (1,1) double {mustBeNonnegative,mustBeFinite} = 5
    end
    timer = tic;
    [path,status,expanded] = search(scene.grid,scene.start,scene.goal,...
        scene.goalM,scene.goalRad,scene.margin,method=="hybrid",timer,seconds);
    d.ms = toc(timer)*1000;
    d.method = method;
    d.status = status;
    d.expanded = expanded;
    d.seconds = seconds;
    d.nodes = path;
    d.raw = [];
    d.smooth = [];
    if status=="found"
        d.raw = lab.racing.detour_review(scene,path,false);
        d.smooth = lab.racing.detour_review(scene,path,true);
    end
end

function [path,status,count] = search(grid,start,goal,tol,rad,margin,hybrid,timer,seconds)
    p = lab.racing.sim1_parameters();
    h = grid.cell;
    [nr,nc] = size(grid.free);
    startCell = floor((start(1:2)-grid.origin)/h)+1;
    goalCell = floor((goal(1:2)-grid.origin)/h)+1;
    first = (startCell(1)-1)*nr+startCell(2);
    last = (goalCell(1)-1)*nr+goalCell(2);
    target = start(1:2)+h*(goalCell-startCell);
    count = 0;
    path = [];
    status = "budget";
    if seconds==0, return; end
    free = grid.free;
    free([1 end],:) = false;
    free(:,[1 end]) = false;
    clearance = h*wallDistance(free);
    % Early proof of disconnection even for a point. The reverse distance
    % field also guides the heading search around the inside of the bend.
    field = h*goalDistance(free,last);
    if toc(timer)>=seconds, return; end
    status = "exhausted";
    if ~isfinite(field(first)), return; end
    if hybrid
        angles = 36;
        steer = [p.steer(1) -.30 -.15 0 .15 .30 p.steer(2)];
        % Exact constant-steer primitive from 2.1 at 1 m/s, sampled every
        % 2.5 cm. Rotate this template to each expanded rear pose.
        step = .25;
        m = 10;
        x = zeros(m,numel(steer));
        y = x;
        turn = x;
        p.dt = step/m;
        for j = 1:numel(steer)
            state = [0 0 0 1];
            for i = 1:m
                state = lab.racing.bicycle(state,[steer(j) 0],p);
                x(i,j) = state(1);
                y(i,j) = state(2);
                turn(i,j) = state(3);
            end
        end
        % Cover each half of the padded body by one disk. Include the
        % worst-case rounding of the query and the blocked grid cell.
        offset = p.length/4+margin/2;
        radius = hypot(offset,p.width/2+margin)+sqrt(2)*h;
        px = [x+(p.lr-offset)*cos(turn);x+(p.lr+offset)*cos(turn)];
        py = [y+(p.lr-offset)*sin(turn);y+(p.lr+offset)*sin(turn)];
        rows = ceil(nr/2);
        plane = rows*ceil(nc/2);
        countBins = plane*angles;
        first = ceil(startCell(2)/2)+rows*(ceil(startCell(1)/2)-1)+...
            plane*mod(round(start(3)*angles/(2*pi)),angles);
    else
        offsets = [1 0; 1 1; 0 1;-1 1;-1 0;-1 -1;0 -1;1 -1];
        jump = nr*offsets(:,1)+offsets(:,2);
        ds = h*vecnorm(offsets,2,2);
        countBins = nr*nc;
    end
    % One best cost per discrete state. Store immutable parents so that
    % reducing a bin cost never edits an already generated arc in place.
    best = inf(countBins,1);
    best(first) = 0;
    closed = false(countBins,1);
    labels = zeros(countBins,7); % pose, g, parent label, bin, incoming steer
    labels(1,:) = [start 0 0 first 0];
    used = 1;
    priority = zeros(countBins,1);
    queue = zeros(countBins,1);
    queue(1) = 1;
    n = 1;
    while n>0
        if toc(timer)>=seconds
            status = "budget";
            return
        end
        [~,which] = min(priority(1:n));
        id = queue(which);
        queue(which) = queue(n);
        priority(which) = priority(n);
        n = n-1;
        q = labels(id,1:3);
        key = labels(id,6);
        if closed(key), continue; end
        closed(key) = true;
        count = count+1;
        distance = hypot(q(1)-goal(1),q(2)-goal(2));
        yaw = q(3)-goal(3);
        if (~hybrid && key==last) || ...
                (hybrid && distance<=tol && abs(atan2(sin(yaw),cos(yaw)))<=rad)
            % Trace the parent chain backward and reverse exactly once.
            back = zeros(count,1);
            i = count;
            while id>0
                back(i) = id;
                id = labels(id,5);
                i = i-1;
            end
            path = labels(back(i+1:end),[1 2 3 7]);
            status = "found";
            return
        end
        if hybrid
            c = cos(q(3)); b = sin(q(3));
            ix = floor((q(1)+c*px-b*py-grid.origin(1))/h);
            iy = floor((q(2)+b*px+c*py-grid.origin(2))/h);
            valid = all(ix>=0 & ix<nc & iy>=0 & iy<nr,1);
            which = 1+ix*nr+iy;
            which(:,~valid) = 1;
            moves = find(valid & all(clearance(which)>radius,1));
            if isempty(moves), continue; end
            dx = x(end,moves)'; dy = y(end,moves)';
            trial = q+[c*dx-b*dy b*dx+c*dy turn(end,moves)'];
            ij = floor((trial(:,1:2)-grid.origin)/h);
            cellId = 1+ij(:,1)*nr+ij(:,2);
            bins = 1+floor(ij(:,1)/2)*rows+floor(ij(:,2)/2)+...
                plane*mod(round(trial(:,3)*angles/(2*pi)),angles);
            wheel = steer(moves)';
            rate = abs(wheel-labels(id,7));
            lengthCost = step+.08*abs(wheel)+.14*rate;
            heuristic = field(cellId);
        else
            next = key+jump;
            moves = find(free(next) & free(key+offsets(:,1)*nr) & free(key+offsets(:,2)));
            if isempty(moves), continue; end
            bins = next(moves);
            cellId = bins;
            trial = [q(1:2)+h*offsets(moves,:) atan2(offsets(moves,2),offsets(moves,1))];
            wheel = zeros(size(moves));
            lengthCost = ds(moves);
            heuristic = hypot(trial(:,1)-target(1),trial(:,2)-target(2));
        end
        % A soft clearance cost discourages hugging walls. Only the full
        % geometric review can decide whether the resulting path is usable.
        cost = labels(id,4)+lengthCost.*(1+8*max(.85-clearance(cellId),0).^2);
        keep = ~closed(bins) & cost<best(bins) & isfinite(heuristic);
        if ~any(keep), continue; end
        % Distinct actions may land in one position/heading bin. Keep the
        % cheapest representative; ties go to the first steering sample.
        if hybrid
            for j = find(keep)'
                if ~keep(j), continue; end
                duplicate = keep & bins==bins(j);
                if nnz(duplicate)>1
                    candidates = find(duplicate);
                    [~,i] = min(cost(candidates));
                    keep(duplicate) = false;
                    keep(candidates(i)) = true;
                end
            end
        end
        best(bins(keep)) = cost(keep);
        k = nnz(keep);
        add = used+(1:k);
        labels(add,:) = [trial(keep,:) cost(keep) repmat(id,k,1) bins(keep) wheel(keep)];
        queue(n+(1:k)) = add;
        priority(n+(1:k)) = cost(keep)+heuristic(keep);
        used = used+k;
        n = n+k;
    end
end

function distance = wallDistance(free)
    % Exact Euclidean distance in cells by two separable minimum passes.
    [nr,nc] = size(free);
    vertical = zeros(nr,nc);
    for j = 1:nc
        vertical(:,j) = min(((1:nr)'-find(~free(:,j))').^2,[],2);
    end
    distance = zeros(nr,nc);
    for j = 1:nc
        distance(:,j) = sqrt(min(vertical+((1:nc)-j).^2,[],2));
    end
end

function field = goalDistance(free,last)
    % Reverse wave on the point grid. No wraparound: the rim is blocked.
    field = inf(size(free));
    if ~free(last), return; end
    field(last) = 0;
    nr = size(free,1);
    live = find(free);
    side = live+[-1 1 -nr nr];
    corner = live+[-nr-1 -nr+1 nr-1 nr+1];
    while true
        next = min(1+min(field(side),[],2),sqrt(2)+min(field(corner),[],2));
        if all(next>=field(live)), return; end
        field(live) = min(next,field(live));
    end
end
