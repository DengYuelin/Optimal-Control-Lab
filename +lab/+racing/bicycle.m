function next = bicycle(x,cmd,p)
    % BICYCLE   Rear axle [x y yaw vx], held steer and acceleration for one dt.
    % Integrate an exact circular arc, including its straight-line limit.
    v = x(4);
    a = cmd(2);
    h = p.dt;
    if v+a*h<0, h = -v/a; end    % no reverse gear
    distance = v*h + 0.5*a*h^2;
    turn = distance*tan(cmd(1))/p.L;
    chord = distance;
    if abs(turn)>1e-8
        chord = distance*sin(turn/2)/(turn/2);
    end
    mid = x(3)+turn/2;
    next = [x(1:2)+chord*[cos(mid) sin(mid)], x(3)+turn, max(0,v+a*h)];
end
