function [road,g] = mission_map(z,scan,source)
    % MISSION_MAP   Build only from this prefix. No previous track or world pose.
    if nargin<3
        source = "bundled";
        if exist('bwskel','file') && license('test','image_toolbox'), source = "extract"; end
    end
    road = [];
    a = lab.racing.slam_frontend(z,scan);
    g = lab.racing.loop_graph(a,scan);
    if ~g.verified, return; end
    if source=="bundled"
        % The thinning fallback is valid only for the recorded first lap.
        % Refuse to splice that skeleton into a new experiment.
        [original,laser] = lab.racing.explore_log();
        n = g.frame;
        j = 4*(n-1)+1;
        assert(n<=numel(laser.t) && isequal(scan.angle,laser.angle) && ...
            max(abs(scan.range(1:n,:)-laser.range(1:n,:)),[],'all')<1e-8 && ...
            max(abs(z{1:j,2:5}-original{1:j,2:5}),[],'all')<1e-8,...
            'lab:Skeleton','New first lap. Extract a new skeleton with Image Processing Toolbox.')
    end
    base = lab.racing.loop_road(g,scan,source);
    road = lab.racing.traffic_road(base);
    % The front end can run past the last accepted keyframe while waiting
    % for the next check. Transfer the relative motion, not the old origin.
    delta = a.pose(end,:)-g.before(end,:);
    angle = g.after(end,3)-g.before(end,3);
    R = [cos(angle) sin(angle);-sin(angle) cos(angle)];
    road.pose = g.after(end,:)+[delta(1:2)*R delta(3)];
    [i,j] = find(road.grid.occupied);
    road.cloud = lab.racing.slam_cloud([road.grid.x(j)' road.grid.y(i)']);
end
