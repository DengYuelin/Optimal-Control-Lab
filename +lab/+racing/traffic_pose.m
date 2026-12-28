function pose = traffic_pose(road,s,d)
    % TRAFFIC_POSE   Station and left-positive offset to [x y road heading].
    if nargin<3, d = 0; end
    r = lab.racing.opt_at(road.rows,s,true);
    pose = [r(:,2:3)+d(:).*[-sin(r(:,4)) cos(r(:,4))] r(:,4)];
end
