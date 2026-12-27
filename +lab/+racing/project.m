function [s,ey,epsi,j] = project(x,p,last)
    % PROJECT   Nearest point on a continuous polyline, local to the last match.
    idx = max(1,last-5):min(numel(p.ds),last+5);
    d = x(1:2)-p.xy(idx,:);
    t = p.tan(idx,:);
    a = min(p.ds(idx),max(0,sum(d.*t,2)));
    dist2 = sum((d-a.*t).^2,2);
    [best,i] = min(dist2);
    j = idx(i);
    s = p.s(j)+a(i);
    ey = sign(t(i,1)*d(i,2)-t(i,2)*d(i,1))*sqrt(best);
    heading = x(3)-atan2(t(i,2),t(i,1));
    epsi = mod(heading+pi,2*pi)-pi;
end
