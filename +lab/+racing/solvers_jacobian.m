function J = solvers_jacobian(x,u,kappa)
    % SOLVERS_JACOBIAN   Hand derivative of one step at fixed road curvature.
    % Columns: s, lateral error, heading error, speed, wheel, steer, accel.
    % As in the finite-difference check, use points away from branch changes.
    I = eye(7);
    wheel = x(5);
    dw = I(5,:);
    avg = 0;
    da = zeros(1,7);
    for i=1:4
        avg = avg+wheel/4;
        da = da+dw/4;
        wheelStep = .2121*(u(1)-wheel);
        if abs(wheelStep)<.032, dw = dw+.2121*(I(6,:)-dw); end
        wheel = wheel+min(.032,max(-.032,wheelStep));
    end
    vx = max(0,x(4)+.02*u(2));
    dvx = (I(4,:)+.02*I(7,:))*(vx>0);
    b = max(.35,1-kappa*x(2));
    db = -kappa*I(2,:)*(b>.35);
    ds = vx*cos(x(3))/b;
    dds = (dvx*cos(x(3))-vx*sin(x(3))*I(3,:)-ds*db)/b;
    yawRate = vx*tan(avg)/.256;
    dYawRate = (dvx*tan(avg)+vx*da/cos(avg)^2)/.256;
    ddrag = .11*sign(vx*yawRate)*(yawRate*dvx+vx*dYawRate);
    active = x(4)+.04*(u(2)-.15-.11*abs(vx*yawRate))>0;
    J = [I(1,:)+.04*dds
         I(2,:)+.04*(dvx*sin(x(3))+vx*cos(x(3))*I(3,:))
         I(3,:)+.04*(dYawRate-kappa*dds)
         (I(4,:)+.04*(I(7,:)-ddrag))*active
         dw];
end
