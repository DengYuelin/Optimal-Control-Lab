function [next,sigma] = opt_step(route,x,u,options)
%OPT_STEP  One 40 ms Frenet prediction, matching racing/advanced/model.hpp.
% State rows [s ey epsi vx wheel]. Control rows [steeringTarget acceleration].
% Inputs are not clipped here so finite differences can cross the box bounds.
    if nargin<4, options = struct(); end
    loop = isfield(options,'loop') && options.loop;
    r = lab.racing.opt_at(route,x(:,1),loop);
    wheel = x(:,5);
    avg = zeros(size(wheel));
    for j = 1:4
        avg = avg+.25*wheel;
        wheel = wheel+min(.032,max(-.032,.2121*(u(:,1)-wheel)));
    end

    % Optional frozen GP: columns 1:3 are normalized centres, 4:5 are
    % posterior weights for yaw-rate and speed-derivative residuals.
    correction = zeros(size(x,1),2);
    sigma = zeros(size(wheel));
    if isfield(options,'basis') && ~isempty(options.basis)
        basis = options.basis;
        d2 = (x(:,4)/1.3-basis(:,1)').^2 + (x(:,5)/.18-basis(:,2)').^2 ...
            + (u(:,2)/3-basis(:,3)').^2;
        kernel = exp(-.5*d2);
        correction = kernel*basis(:,4:5);
        if nargout>1 && isfield(options,'inv') && ~isempty(options.inv)
            sigma = sqrt(max(0,1-sum((kernel*options.inv).*kernel,2)));
        end
    end
    dt = .04;
    vx = max(0,x(:,4)+.5*dt*u(:,2));
    ds = vx.*cos(x(:,3))./max(.35,1-r(:,5).*x(:,2));
    yaw = vx.*tan(avg)/.256 + correction(:,1);
    dv = u(:,2)-.15-.11*abs(vx.*yaw)+correction(:,2);
    next = [x(:,1)+dt*ds, x(:,2)+dt*vx.*sin(x(:,3)),...
        x(:,3)+dt*(yaw-r(:,5).*ds), max(0,x(:,4)+dt*dv), wheel];
end
