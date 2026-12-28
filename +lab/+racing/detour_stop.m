function stop = detour_stop(scene,speed)
    % DETOUR_STOP   Keep one queued action, then apply the 2.12 braking backup.
    % Inspect the old line with the new scan. Test actual separation from the
    % hidden raster only after the stop. This is a short, straight braking tail.
    arguments
        scene (1,1) struct
        speed (1,1) double {mustBePositive,mustBeFinite} = 1.6
    end
    p = lab.racing.sim1_parameters();
    base = scene.base;
    ds = vecnorm(diff(base),2,2);
    s = [0;cumsum(ds)];
    yaw = unwrap(atan2(diff(base(:,2)),diff(base(:,1))));
    dense = linspace(0,s(end),ceil(s(end)/.01)+1)';
    pose = interp1(s,[base [yaw;yaw(end)]],dense);
    gate = find(lab.racing.body_gap(scene.grid,pose,scene.margin,0)<=0,1);
    stop.gateM = Inf;
    if ~isempty(gate), stop.gateM = dense(gate); end
    brake = 3.5;
    stop.reserveM = stop.gateM-speed*p.Ts-speed^2/(2*brake);
    stride = round(p.Ts/p.dt);
    n = stride*(1+ceil(speed/(brake*p.Ts)));
    X = zeros(n+1,4);
    X(1,:) = [scene.start speed];
    for j = 1:n
        X(j+1,:) = lab.racing.bicycle(X(j,:),[0 -brake*(j>stride)],p);
    end
    gap = lab.racing.body_gap(scene.truth,X(:,1:3),0);
    stop.minM = min(gap);
    stop.status = "stopped";
    if stop.minM<=0, stop.status = "contact"; end
    stop.t = (0:stride:n)'*p.dt;
    stop.X = X(1:stride:end,:);
    stop.v = stop.X(:,4);
    stop.s = [0;cumsum(vecnorm(diff(stop.X(:,1:2)),2,2))];
end
