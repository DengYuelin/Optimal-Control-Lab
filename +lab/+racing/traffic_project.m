function [s,d,yaw] = traffic_project(road,xy)
    % TRAFFIC_PROJECT   Project onto the local segment of the closed racing line.
    % Stations wrap into [0,L). Differences must take the short way around.
    r = road.rows;
    n = size(r,1)-1;
    s = zeros(size(xy,1),1);
    for k = 1:numel(s)
        [~,i] = min((xy(k,1)-r(1:n,2)).^2+(xy(k,2)-r(1:n,3)).^2);
        j = [mod(i-2,n)+1;i];
        delta = xy(k,:)-r(j,2:3);
        seg = r(j+1,2:3)-r(j,2:3);
        w = min(1,max(0,sum(delta.*seg,2)./sum(seg.^2,2)));
        [~,b] = min(sum((delta-w.*seg).^2,2));
        a = j(b);
        s(k) = mod(r(a,1)+w(b)*(r(a+1,1)-r(a,1)),road.L);
    end
    ref = lab.racing.opt_at(r,s,true);
    yaw = ref(:,4);
    d = sum((xy-ref(:,2:3)).*[-sin(yaw) cos(yaw)],2);
end
