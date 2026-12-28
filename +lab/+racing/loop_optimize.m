function [pose,report] = loop_optimize(initial,frame,measurement,robust)
    % LOOP_OPTIMIZE   Anchor node 1 and add one SE(2) closure to a scan chain.
    % measurement = [dx dy dpsi] from node 1 to frame, in node 1 coordinates.
    % Only the loop edge can use a Cauchy loss. No Navigation Toolbox needed.
    arguments
        initial (:,3) double {mustBeReal,mustBeFinite}
        frame (1,1) double {mustBeInteger,mustBePositive}
        measurement (1,3) double {mustBeFinite,mustBeReal}
        robust (1,1) logical = false
    end
    n = size(initial,1);
    assert(frame>1 && frame<=n,'lab:LoopFrame','Closure must connect two distinct nodes.')
    from = [(1:n-1)';1];
    to = [(2:n)';frame];
    z = relative(initial,from,to);
    z(end,:) = measurement;
    sigma = [repmat([.025 .025 .004],n-1,1);.04 .04 .012];
    pose = initial;
    for k = 1:24
        [cost,w,residual,d] = objective(pose,z,sigma,from,to,robust);
        if k==1, report.initialCost = cost; report.initialWeight = w; end
        % The derivatives are with respect to world-coordinate increments.
        c = cos(pose(from,3));
        s = sin(pose(from,3));
        u = ones(n,1);
        row = 3*(0:n-1)';
        i = 3*(from-1);
        j = 3*(to-1);
        rows = row+[1 1 1 1 1 2 2 2 2 2 3 3];
        cols = [i+1 i+2 i+3 j+1 j+2 i+1 i+2 i+3 j+1 j+2 i+3 j+3];
        vals = [-c -s d(:,2) c s s -c -d(:,1) -s c -u u];
        A = sparse(rows(:),cols(:),vals(:),3*n,3*n);
        scale = 1./sigma;
        scale(end,:) = scale(end,:)*sqrt(w);
        weight = reshape(scale',[],1);
        J = spdiags(weight,0,3*n,3*n)*A(:,4:end);
        b = weight.*reshape(residual',[],1);
        step = [0 0 0; reshape(-(J\b),3,[])'];
        if norm(step(:),Inf)<1e-8, break; end
        alpha = 1;
        while alpha>=1/1024 && objective(pose+alpha*step,z,sigma,from,to,robust)>=cost
            alpha = alpha/2;
        end
        if alpha<1/1024, break; end
        pose = pose+alpha*step;
    end
    [report.finalCost,report.finalWeight,e] = objective(pose,z,sigma,from,to,robust);
    report.residual = e(end,:);
    report.iterations = k;
end

function [cost,w,e,d] = objective(x,z,sigma,from,to,robust)
    d = relative(x,from,to);
    e = d-z;
    e(:,3) = atan2(sin(e(:,3)),cos(e(:,3)));
    sq = sum((e./sigma).^2,2);
    w = 1;
    if robust
        w = 1/(1+sq(end)/9);
        sq(end) = 9*log1p(sq(end)/9);
    end
    cost = .5*sum(sq);
end

function d = relative(pose,from,to)
    c = cos(pose(from,3));
    s = sin(pose(from,3));
    v = pose(to,:)-pose(from,:);
    d = [c.*v(:,1)+s.*v(:,2) -s.*v(:,1)+c.*v(:,2) v(:,3)];
end
