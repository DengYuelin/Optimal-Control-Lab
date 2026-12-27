function obj = pendulum(m,l,dt)
    % PENDULUM   Point mass with theta = 0 down, theta = pi upright.
    % x = [theta; omega] in rad and rad/s. Input u is a torque in N m.
    % [xnext,A,B,D2] = obj.step(x,u) differentiates the sampled step.
    if nargin < 1, m = 1; end
    if nargin < 2, l = 1; end
    if nargin < 3, dt = 0.05; end
    validateattributes(m,{'double'},{'scalar','positive','finite','real'});
    validateattributes(l,{'double'},{'scalar','positive','finite','real'});
    validateattributes(dt,{'double'},{'scalar','positive','finite','real'});

    obj.m = m;
    obj.l = l;
    obj.g = 9.81;
    obj.I = m*l^2;
    obj.dt = dt;
    obj.step = @(x,u) take_step(x,u,obj);
end

function [xnext,A,B,D2] = take_step(x,u,obj)
    % Semi-implicit Euler uses the new velocity in the angle update.
    h = obj.dt;
    g_l = obj.g/obj.l;
    omegaNext = x(2) + h*(u/obj.I - g_l*sin(x(1)));
    xnext = [x(1) + h*omegaNext; omegaNext];
    if nargout < 2, return; end

    a = -g_l*cos(x(1));
    A = [1+h^2*a h; h*a 1];
    B = [h^2; h]/obj.I;
    if nargout < 4, return; end

    % D2(:,:,i) is the Hessian of component i in s = [x;u].
    D2 = zeros(3,3,2);
    D2(1,1,1) = h^2*g_l*sin(x(1));
    D2(1,1,2) = h*g_l*sin(x(1));
end
