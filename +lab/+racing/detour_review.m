function a = detour_review(scene,nodes,smooth,scale)
    % DETOUR_REVIEW   Densify a detour, then check the padded body and limits.
    % Nodes store [xR yR yaw incomingSteer]. Grid nodes have zero steering.
    if nargin<4, scale = .45; end
    validateattributes(scale,{'double'},{'scalar','positive','finite','real'})
    p = lab.racing.sim1_parameters();
    g = scene.goal;
    xy = nodes(:,1:2);
    yaw = nodes(:,3);
    if smooth
        [xy,yaw,kappa] = regularize(xy,scene.start,g,scale);
    elseif any(nodes(:,4)~=0)
        % Insert 10 exact samples along each 25 cm bicycle primitive.
        n = 10;
        d = (0:n-1)'*.25/n;
        angle = yaw(1:end-1)';
        bend = tan(nodes(2:end,4)')/p.L;
        half = .5*d*bend;
        chord = d.*sincArc(half);
        x = xy(1:end-1,1)'+chord.*cos(angle+half);
        y = xy(1:end-1,2)'+chord.*sin(angle+half);
        xy = [x(:) y(:);xy(end,:)];
        yaw = [reshape(angle+2*half,[],1);yaw(end)];
        kappa = [repelem(bend',n);bend(end)];
    else
        % Every A* segment is straight. A heading jump at a corner
        % requests the equivalent turn over one local sampling interval.
        yaw = yaw(2:end);
        ds = vecnorm(diff(xy),2,2);
        turns = diff(unwrap(yaw));
        k = [0;2*turns./(ds(1:end-1)+ds(2:end));0];
        n = ceil(ds/.025);
        from = repelem((1:numel(ds))',n);
        t = ((0:numel(from)-1)'-repelem(cumsum(n)-n,n))./repelem(n,n);
        xy = [xy(from,:)+t.*(xy(from+1,:)-xy(from,:));xy(end,:)];
        yaw = [yaw(from);yaw(end)];
        kappa = [k(from);0];
    end
    a.pose = [xy unwrap(yaw)];
    a.s = [0;cumsum(vecnorm(diff(xy),2,2))];
    a.kappa = kappa;
    a.wheel = atan(p.L*kappa);
    a.gap = lab.racing.body_gap(scene.grid,a.pose,scene.margin);
    a.minM = min(a.gap);
    a.lengthM = a.s(end);
    a.endM = norm(xy(end,:)-g(1:2));
    turn = yaw(end)-g(3);
    a.endRad = abs(atan2(sin(turn),cos(turn)));
    a.reason = "ok";
    if a.minM<=0
        a.reason = "footprint";
    elseif min(a.wheel)<p.steer(1)-1e-9 || max(a.wheel)>p.steer(2)+1e-9
        a.reason = "steering";
    elseif a.endM>scene.goalM || a.endRad>scene.goalRad
        a.reason = "goal";
    end
    a.accepted = a.reason=="ok";
end

function y = sincArc(x)
    y = ones(size(x));
    idx = abs(x)>1e-9;
    y(idx) = sin(x(idx))./x(idx);
end

function [xy,yaw,kappa] = regularize(xy,start,goal,scale)
    % Fit a curve with prescribed endpoint positions and tangents. Penalize
    % second differences at fixed arc-length spacing on the original path.
    s = [0;cumsum(vecnorm(diff(xy),2,2))];
    n = ceil(s(end)/.02)+1;
    h = s(end)/(n-1);
    xy = interp1(s,xy,linspace(0,s(end),n)');
    D = diff(speye(n),2,1);
    A = speye(n)+(scale/h)^4*(D'*D);
    fixed = [1 2 n-1 n];
    active = 3:n-2;
    xy(fixed,:) = [start(1:2);start(1:2)+h*[cos(start(3)) sin(start(3))];...
        goal(1:2)-h*[cos(goal(3)) sin(goal(3))];goal(1:2)];
    xy(active,:) = A(active,active)\(xy(active,:)-A(active,fixed)*xy(fixed,:));
    delta = diff(xy);
    theta = unwrap(atan2(delta(:,2),delta(:,1)));
    step = vecnorm(delta,2,2);
    k = 2*diff(theta)./(step(1:end-1)+step(2:end));
    kappa = [k(1);k;k(end)];
    yaw = [theta(1);(theta(1:end-1)+theta(2:end))/2;theta(end)];
end
