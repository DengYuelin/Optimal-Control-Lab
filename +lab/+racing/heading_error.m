function epsi = heading_error(s,yaw,p,segment)
    % HEADING_ERROR   Each tangent represents the midpoint of its segment.
    % Either adjacent projection at a vertex now selects the same interval.
    mid = p.midS;
    j = segment - (s<mid(segment));
    j = min(numel(mid)-1,max(1,j));
    f = min(1,max(0,(s-mid(j))/(mid(j+1)-mid(j))));
    psi = p.midYaw(j)+f*(p.midYaw(j+1)-p.midYaw(j));
    epsi = mod(yaw-psi+pi,2*pi)-pi;
end
