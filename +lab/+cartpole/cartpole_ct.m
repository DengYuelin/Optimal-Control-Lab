function [xdot,A,B] = cartpole_ct(x, u, obj)
    % CARTPOLE_CT   x = [p; theta; v; omega], theta=0 hangs down.
    % The mass matrix solve is the original nonlinear model.
    s = sin(x(2)); c = cos(x(2)); % sin(theta) and cos(theta)

    M = [obj.mc+obj.mp, obj.mp*obj.l*c; obj.mp*obj.l*c, obj.mp*obj.l^2];
    C = [0 -obj.mp*x(4)*obj.l*s; 0 0];
    G = [0; obj.mp*obj.g*obj.l*s];
    forceAxis = [1; 0];
    xdot = [x(3:4); M\(forceAxis*u - C*x(3:4) - G)];
    if nargout < 2, return; end

    % Differentiate the accelerations in the lesson 1.8 model.
    % Write a = n/D and b = -(cos(theta)*a + g*sin(theta))/l.
    % Eliminating n from the quotient rule avoids repeating the solve.
    D = obj.mc + obj.mp*s^2;
    a = xdot(3);
    dn = obj.mp*(obj.l*c*x(4)^2 + obj.g*(c^2-s^2));
    da = (dn - a*2*obj.mp*s*c)/D;
    dw = 2*obj.mp*obj.l*s*x(4)/D;
    A = [0 0 1 0; 0 0 0 1; 0 da 0 dw;
         0 (s*a-c*da-obj.g*c)/obj.l 0 -c*dw/obj.l];
    B = [0;0;1/D;-c/(obj.l*D)];
end
