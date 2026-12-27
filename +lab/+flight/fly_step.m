function y = fly_step(x,u,c)
    % FLY_STEP   One physical outer-loop step under a held acceleration.
    p = x(1:3,:);
    v = x(4:6,:);
    a = u - c.drag*v.*abs(v) + lab.flight.disturbance(p(1,:),c.wind);
    y = [p+c.dt*v+0.5*c.dt^2*a; v+c.dt*a];
end
