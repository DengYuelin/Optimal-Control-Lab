function scan = traffic_scan(road,ego,leader,scan)
    % TRAFFIC_SCAN   Simulate a scan, occluding rays with one moving rectangle.
    % Both inputs are actual rear-axle poses [xR yR psi]. Only publish ranges
    % and bearings to the detector. Use [] for the empty-track control.
    % A supplied scan is the instantaneous wall observation from INI.
    if nargin<4, scan = lab.racing.map_scan(road.grid,ego); end
    if isempty(leader), return; end
    p = lab.racing.sim1_parameters();
    laser = ego(1:2)+(p.lr+p.lidarX)*[cos(ego(3)) sin(ego(3))];
    c = cos(leader(3));
    s = sin(leader(3));
    origin = (laser-leader(1:2))*[c -s;s c]-[p.lr 0];
    extent = [p.length p.width]/2;
    bearing = scan.angle+ego(3)-leader(3);
    dir = [cos(bearing) sin(bearing)];
    dir(abs(dir)<eps) = eps;
    % Intersect both slabs in body coordinates before taking the first hit.
    a = (-extent-origin)./dir;
    b = (extent-origin)./dir;
    enter = max(min(a,b),[],2);
    leave = min(max(a,b),[],2);
    hit = enter>0 & enter<=leave & enter<=6 & enter<scan.range';
    scan.range(hit) = enter(hit);
end
