function [cloud,pose,info] = particle_step(field,cloud,step,angle,range,stream)
    % PARTICLE_STEP   Global lidar initialization or one wheel/gyro prediction.
    % Empty cloud requests a global search. No truth or true station input.
    angle = angle(:);
    range = range(:);
    n = 2048;
    if isempty(cloud)
        % Scan-guided proposal, not an exact posterior from a uniform prior.
        cost = lab.racing.scan_cost(field,field.grid,angle(1:6:end),range(1:6:end));
        [~,ix] = mink(cost,128);
        cloud = repelem(field.grid(ix,:),16,1);
        cloud = cloud+(rand(stream,n,3)-.5).*[.30 .30 pi/24];
    else
        assert(isequal(size(cloud),[n 3]) && isequal(size(step),[1 3]) && ...
            all(isfinite(step)),'lab:Particles','Expected a full cloud and one body increment.')
        c = cos(cloud(:,3));
        s = sin(cloud(:,3));
        cloud = cloud+[c*step(1)-s*step(2) s*step(1)+c*step(2) repmat(step(3),n,1)];
        cloud = cloud+randn(stream,n,3).*[.014 .014 .007];
    end
    loss = lab.racing.scan_cost(field,cloud,angle(1:3:end),range(1:3:end));
    [best,i] = min(loss);
    weight = exp(-4*(loss-best)/.085^2);
    weight = weight/sum(weight);
    info.ess = 1/sum(weight.^2);
    % Use the cluster around the best hypothesis. Averaging distant turns
    % can put the returned position inside a wall.
    delta = cloud-cloud(i,:);
    delta(:,3) = atan2(sin(delta(:,3)),cos(delta(:,3)));
    mode = hypot(delta(:,1),delta(:,2))<.35 & abs(delta(:,3))<.2;
    info.mass = sum(weight(mode));
    pose = cloud(i,:)+weight(mode)'*delta(mode,:)/info.mass;
    % Systematic resampling after every scan. No Statistics Toolbox required.
    cdf = cumsum(weight);
    cdf(end) = 1;
    points = ((0:n-1)'+rand(stream))/n;
    indices = discretize(points,[0;cdf]);
    cloud = cloud(indices,:);
end
