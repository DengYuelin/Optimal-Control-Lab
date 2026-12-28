function r = relocalize(scans,step,prior,map,field,streams,threshold)
    % RELOCALIZE   Local ICP, cold-start particles, and recovery on scan mismatch.
    % prior: two initial poses for the near and lost ICP experiments.
    n = numel(scans.t);
    assert(isequal(size(step),[n-1 3]) && isequal(size(prior),[2 3]),...
        'lab:Frames','Match each odometry increment to consecutive scans.')
    r.pose = zeros(n,3,4);
    r.accept = false(n,4);
    r.mass = NaN(n,2);
    r.ess = NaN(n,2);
    r.costM = zeros(n,1);
    r.alarm = NaN;
    consecutive = 0;
    cloud = [];
    reset = [];
    step = [0 0 0;step];
    for j = 1:n
        angle = scans.angle;
        range = scans.range(j,:)';
        for i = 1:2
            if j==1
                seed = prior(i,:);
            else
                seed = r.pose(j-1,:,i);
                c = cos(seed(3)); s = sin(seed(3));
                seed = seed+[step(j,1:2)*[c s;-s c] step(j,3)];
            end
            [r.pose(j,:,i),info] = lab.racing.icp_match(map,seed,angle,range);
            r.accept(j,i) = info.ok;
        end
        % ICP fits only nearby returns. Monitor ALL beams, including rejects.
        r.costM(j) = sqrt(lab.racing.scan_cost(field,r.pose(j,:,2),angle,range));
        if r.costM(j)>threshold || ~r.accept(j,2)
            consecutive = consecutive+1;
        else
            consecutive = 0;
        end
        if consecutive==3 && isnan(r.alarm), r.alarm = scans.t(j); end
        [cloud,r.pose(j,:,3),info] = lab.racing.particle_step(field,cloud,step(j,:),angle,range,streams.cold);
        r.mass(j,1) = info.mass;
        r.ess(j,1) = info.ess;
        r.accept(j,3) = info.mass>.6;
        if isnan(r.alarm)
            r.pose(j,:,4) = r.pose(j,:,2);
            r.accept(j,4) = r.accept(j,2);
        else
            [reset,r.pose(j,:,4),info] = lab.racing.particle_step(field,reset,step(j,:),angle,range,streams.reset);
            r.mass(j,2) = info.mass;
            r.ess(j,2) = info.ess;
            r.accept(j,4) = info.mass>.6;
        end
    end
end
