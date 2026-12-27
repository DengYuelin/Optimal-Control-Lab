function [p,dp,ddp,dddp,ddddp] = path(s)
    % PATH   Given corridor centre in world coordinates (metres, z up).
    % Each column corresponds to one dimensionless progress value.
    % Derivatives are with respect to s, not time. No timing is imposed.
    s = reshape(s,1,[]);
    p = [6*s; 1.15*sin(2*pi*s); 1+s+0.35*sin(pi*s)];
    if nargout<2, return; end
    z = zeros(size(s));
    dp = [6+z; 1.15*(2*pi)*cos(2*pi*s); 1+0.35*pi*cos(pi*s)];
    if nargout<3, return; end
    ddp = [z; -1.15*(2*pi)^2*sin(2*pi*s); -0.35*pi^2*sin(pi*s)];
    if nargout<4, return; end
    dddp = [z; -1.15*(2*pi)^3*cos(2*pi*s); -0.35*pi^3*cos(pi*s)];
    if nargout<5, return; end
    ddddp = [z; 1.15*(2*pi)^4*sin(2*pi*s); 0.35*pi^4*sin(pi*s)];
end
