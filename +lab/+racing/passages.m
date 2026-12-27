function [ey,speed] = passages(a,g)
    % PASSAGES   Interpolate across the two actual samples straddling each first crossing.
    ey = zeros(size(g));
    speed = zeros(size(g));
    for i = 1:numel(g)
        k = find(a.s>=g(i)-1e-10,1);
        if k==1
            ey(i) = a.ey(1);
            speed(i) = a.X(1,4);
        else
            f = (g(i)-a.s(k-1))/(a.s(k)-a.s(k-1));
            ey(i) = [1-f f]*a.ey(k-1:k);
            speed(i) = [1-f f]*a.X(k-1:k,4);
        end
    end
end
