function a = slam_frontend(z,scan,gyroBias)
    % SLAM_FRONTEND   Predict from onboard data, then match only to past keyframes.
    % Rear axle starts at [0 0 0]. Both routes receive the same added bias
    % (rad/s). No map, absolute poses or distance along the course are inputs.
    if nargin<3, gyroBias = .01; end
    validateattributes(gyroBias,{'double'},{'scalar','real','finite'})
    % The three lessons share the same deterministic result for an identical
    % recording. Any input change starts a fresh, empty submap.
    persistent previous
    if ~isempty(previous) && previous.bias==gyroBias && ...
            isequaln(previous.scan,scan) && isequaln(previous.z,z)
        a = previous.result;
        return
    end
    a = process(z,scan,gyroBias);
    previous = struct('z',z,'scan',scan,'bias',gyroBias,'result',a);
end

function a = process(z,scan,gyroBias)
    p = lab.racing.sim1_parameters();
    n = numel(scan.t);
    stride = round(p.Ts/p.dt);
    assert(n>=2 && isequal(size(scan.range),[n numel(scan.angle)]) && ...
        height(z)==1+stride*(n-1) && all(isfinite(scan.t(:))) && ...
        max(abs(z.t(1:stride:end)-scan.t(:)))<1e-8 && all(isfinite(scan.angle(:))),...
        'lab:SlamClock','Use simultaneous, consecutive scans on the control clock.')
    z.gyroZ = z.gyroZ+gyroBias;
    move = lab.racing.icp_motion(z);
    a.bias = gyroBias;
    a.t = scan.t(:);
    a.odom = zeros(n,3);
    a.pose = zeros(n,3);
    a.prediction = zeros(n,3);
    a.accepted = false(n,1);
    a.matches = zeros(n,1);
    a.fitM = nan(n,1);
    a.ratio = zeros(n,1);
    a.anchor = zeros(n,1);
    a.oldest = zeros(n,1);
    a.key = zeros(n,1);
    a.rangeM = 6;
    a.keep = 10;
    a.keyDistance = .35;
    a.keyAngle = deg2rad(12);
    count = 0;
    history = cell(a.keep,1);
    for k = 1:n
        rho = scan.range(k,:)';
        rho(rho>a.rangeM) = NaN;
        if k>1
            a.odom(k,:) = compose(a.odom(k-1,:),move(k-1,:));
            seed = compose(a.pose(k-1,:),move(k-1,:));
            a.prediction(k,:) = seed;
            a.anchor(k) = a.key(count);
            a.oldest(k) = a.key(max(1,count-a.keep+1));
            % The active target deliberately excludes the current scan.
            [proposal,info] = lab.racing.icp_match(target,seed,scan.angle,rho);
            a.matches(k) = info.n;
            a.fitM(k) = info.rms;
            a.ratio(k) = info.ratio;
            delta = proposal-seed;
            a.accepted(k) = info.ok && info.n>=24 && norm(delta(1:2))<.15 && abs(delta(3))<.10;
            a.pose(k,:) = seed;
            if ~a.accepted(k), continue; end
            % Suppress corrections along weakly observed directions. Motion
            % is more trustworthy than the weak direction of a straight wall.
            G = info.normalGram;
            K = G/(G+.10*eye(2));
            a.pose(k,:) = seed+[delta(1:2)*K .45*delta(3)];
            d = a.pose(k,:)-a.pose(a.anchor(k),:);
            if norm(d(1:2))<a.keyDistance && abs(d(3))<a.keyAngle
                continue
            end
        end
        valid = isfinite(rho) & rho>0;
        assert(nnz(valid)>=12,'lab:SlamStart','An initial scan needs at least 12 useful rays.')
        count = count+1;
        a.key(count) = k;
        history{1+mod(count-1,a.keep)} = lab.racing.scan_points(...
            repmat(a.pose(k,:),nnz(valid),1),scan.angle(valid),rho(valid),[p.lr+p.lidarX 0 0]);
        % One centroid per 5 cm cell, so repeated returns do not dominate
        % the tangent fit. Replace the oldest keyframe as new ones arrive.
        pts = vertcat(history{:});
        [~,~,id] = unique(floor(pts/.05),'rows');
        xy = [accumarray(id,pts(:,1),[],@mean) accumarray(id,pts(:,2),[],@mean)];
        target = lab.racing.slam_cloud(xy);
    end
    a.key = a.key(1:count);
end

function pose = compose(pose,move)
    c = cos(pose(3));
    s = sin(pose(3));
    pose = pose+[move(1:2)*[c s;-s c] move(3)];
end
