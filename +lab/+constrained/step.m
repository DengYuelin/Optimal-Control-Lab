function [xn,A,B] = step(x,u,h,drag)
    % STEP   Hold lateral acceleration over one sample. Supports batches.
    v = x(2,:);
    a = u-drag*v.*abs(v);
    xn = [x(1,:)+h*v+0.5*h^2*a; v+h*a];
    if nargout<2, return; end
    B = [0.5*h^2;h];
    A = [1 h;0 1]-B*[0 2*drag*abs(v)];
end
