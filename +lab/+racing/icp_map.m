function target = icp_map(angle,range)
    % ICP_MAP   Wall tangent estimates from the RCA2 map or one previous scan.
    % target = lab.racing.icp_map()            % fixed world coordinates
    % target = lab.racing.icp_map(angle,rho)  % previous rear-axle coordinates
    if nargin==0
        p = lab.racing.scenario();
        % Midpoints of occupied/free cell edges, as in lesson 3.2.
        [iy,ix] = find(diff(p.wall,1,2));
        [jy,jx] = find(diff(p.wall,1,1));
        xy = p.origin+p.cell*[ix iy-.5;jx-.5 jy];
        target = lab.racing.slam_cloud(xy);
    else
        p = lab.racing.sim1_parameters();
        assert(numel(angle)==numel(range),'lab:Scan','Use one range per bearing.')
        angle = angle(:);
        range = range(:);
        keep = isfinite(angle) & range>0 & range<30;
        xy = lab.racing.scan_points(zeros(nnz(keep),3),angle(keep),range(keep),...
            [p.lr+p.lidarX 0 0]);
        target = lab.racing.slam_cloud(xy,false);
    end
end
