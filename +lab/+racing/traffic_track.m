function [track,obs] = traffic_track(road,ego,scan,prev,dt)
    % TRAFFIC_TRACK   Map residuals, single-target association and a CV filter.
    % ego is the estimated rear-axle pose. Pass [] as prev on the first call.
    % x = [centre x; centre y; vx; vy] in the launch frame, age in seconds.
    obs = clusters(road,ego,scan);
    empty = struct('valid',false,'hits',0,'x',zeros(4,1),'P',eye(4),'age',Inf);
    Hobs = [eye(2) zeros(2)];
    V = .025^2*eye(2);
    obs.match = 0;
    if ~isempty(prev) && prev.hits>0
        A = [eye(2) dt*eye(2);zeros(2) eye(2)];
        G = [dt^2/2*eye(2);dt*eye(2)];
        x = A*prev.x;
        Pi = A*prev.P*A'+3^2*(G*G');
        S = Hobs*Pi*Hobs'+V;
        e = obs.centres-(Hobs*x)';
        [cost,j] = min(sum((e/S).*e,2));
        if ~isempty(j) && cost<=12
            % Joseph update as in kalman_step, after choosing the observation.
            Ke = Pi*Hobs'/S;
            D = eye(4)-Ke*Hobs;
            track = prev;
            track.x = x+Ke*e(j,:)';
            track.P = D*Pi*D'+Ke*V*Ke';
            track.hits = prev.hits+1;
            track.valid = track.hits>=3;
            track.age = 0;
            obs.match = j;
            return
        elseif prev.valid && prev.age+dt<=.40+1e-10
            track = prev;
            track.x = x;
            track.P = Pi;
            track.age = prev.age+dt;
            return
        end
    end
    track = empty;
    if isempty(obs.centres), return; end
    % Nearest candidate seeds a tentative track, with no velocity evidence.
    obs.match = 1;
    track.x(1:2) = obs.centres(1,:)';
    track.P = blkdiag(V,1.8^2*eye(2));
    track.hits = 1;
    track.age = 0;
end

function obs = clusters(road,q,scan)
    map = road.grid;
    p = lab.racing.sim1_parameters();
    laser = q(1:2)+(p.lr+p.lidarX)*[cos(q(3)) sin(q(3))];
    rho = scan.range(:);
    b = scan.angle(:)+q(3);
    points = laser+rho.*[cos(b) sin(b)];
    ij = floor((points-map.origin)/map.cell);
    [ny,nx] = size(map.free);
    id = find(rho>0 & rho<=6 & all(ij>=1 & ij<[nx-1 ny-1],2));
    % Allow a one-cell registration error around walls and unknown cells.
    cellId = 1+ij(id,2)+ny*ij(id,1);
    pad = [-1 0 1]+ny*[-1;0;1];
    id = id(all(map.free(cellId+pad(:)'),2));
    obs.residual = points(id,:);
    obs.centres = zeros(0,2);
    if numel(id)<4, return; end
    breaks = diff(id)>1 | vecnorm(diff(points(id,:),1,1),2,2)>.08;
    cuts = [0;find(breaks);numel(id)];
    for j = find(diff(cuts)>=4)'
        a = points(id(cuts(j)+1:cuts(j+1)),:);
        span = norm(a(end,:)-a(1,:));
        if span<.07 || span>hypot(p.length,p.width)+.02, continue; end
        [~,k] = min(sum((road.rows(:,2:3)-mean(a,1)).^2,2));
        centre = rectangle(a,laser,road.rows(k,4),[p.length p.width]/2);
        obs.centres(end+1,:) = centre;
    end
    [~,order] = sort(vecnorm(obs.centres-laser,2,2));
    obs.centres = obs.centres(order,:);
end

function centre = rectangle(points,laser,yaw,half)
    % Estimate the offset of the visible edges to the vehicle centre.
    % Resolve an ambiguous single edge using a weak road-heading prior.
    angle = yaw+deg2rad(-45:1:45);
    c = cos(angle);
    s = sin(angle);
    d = points-laser;
    u = d(:,1)*c+d(:,2)*s;
    v = d(:,2)*c-d(:,1)*s;
    [x,a] = support(u,half(1));
    [y,b] = support(v,half(2));
    residual = abs(max(a,b));
    [~,k] = min(mean(residual.^2,1)+(.005*(angle-yaw)).^2);
    centre = laser+[x(k) y(k)]*[c(k) s(k);-s(k) c(k)];
end

function [z,dist] = support(u,h)
    lo = min(u,[],1);
    hi = max(u,[],1);
    z = (lo+hi)/2;
    % Left/right support is visible only when all hits have the same sign.
    z(lo>0) = lo(lo>0)+h;
    z(hi<0) = hi(hi<0)-h;
    dist = abs(u-z)-h;
end
