function xy = scan_points(pose,angle,range,mount)
    % SCAN_POINTS   Transform beam endpoints to world coordinates via the rear axle.
    % pose: one [xR yR psi] per beam. mount: [forward left yaw] relative to rear.
    arguments
        pose (:,3) double {mustBeReal,mustBeFinite}
        angle (:,1) double {mustBeReal,mustBeFinite}
        range (:,1) double {mustBeReal,mustBeFinite,mustBePositive}
        mount (1,3) double {mustBeReal,mustBeFinite}
    end
    assert(size(pose,1)==numel(range) && numel(angle)==numel(range),...
        'lab:Scan','Each beam needs a time-matched pose, bearing and range.')
    bodyX = mount(1)+range.*cos(angle+mount(3));
    bodyY = mount(2)+range.*sin(angle+mount(3));
    c = cos(pose(:,3));
    s = sin(pose(:,3));
    xy = pose(:,1:2)+[c.*bodyX-s.*bodyY, s.*bodyX+c.*bodyY];
end
