function out = speed_envelope(ds,kappa,mu,cap,use,closed)
    % SPEED_ENVELOPE   Bound speed by curvature, acceleration and braking.
    % N curvatures, one per station. ds(i) is the distance to its successor
    % in m. For a closed lap include N->1; for an open path use N-1 lengths.
    % cap in m/s can be a scalar or N upper bounds (zero requests a stop).
    arguments
        ds (:,1) double {mustBeReal,mustBeFinite,mustBePositive}
        kappa (:,1) double {mustBeReal,mustBeFinite}
        mu (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
        cap (:,1) double {mustBeReal,mustBeFinite,mustBeNonnegative} = 3.4
        use (1,1) double {mustBeReal,mustBeFinite,mustBePositive,mustBeLessThanOrEqual(use,1)} = .76
        closed (1,1) logical = true
    end
    n = numel(kappa);
    assert(n>=2 && numel(ds)==n-1+closed && (isscalar(cap) || numel(cap)==n),...
        'lab:SpeedSize','Check the station count, caps and closing segment.')
    out.grip = mu*9.81*use;
    reserve = mu*9.81*sqrt(1-use^2);
    out.drive = min([2.5 .52*out.grip reserve]);
    out.brake = min([3.5 .65*out.grip reserve]);
    v2 = min(cap.^2,out.grip./max(abs(kappa),1e-6));
    out.point = sqrt(v2);
    ahead = [2:n 1];
    % Any bound propagates at most one lap in either direction. A second
    % sweep lets a bound that crossed the seam reach the remaining stations.
    for pass = 1:(1+closed)
        for i = 1:numel(ds)
            j = ahead(i);
            v2(j) = min(v2(j),v2(i)+2*out.drive*ds(i));
        end
        if pass==1, out.forward = sqrt(v2); end
        for i = numel(ds):-1:1
            j = ahead(i);
            v2(i) = min(v2(i),v2(j)+2*out.brake*ds(i));
        end
    end
    out.v = sqrt(v2);
end
