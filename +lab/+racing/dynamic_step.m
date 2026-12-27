function [next,z] = dynamic_step(x,z,cmd,p,q,model)
    % DYNAMIC_STEP   Only replace lateral motion. Retain the 2.3 longitudinal model.
    % x = [rear x, rear y, yaw, vx], z = [vy at CG, yaw rate].
    [z,motion] = lab.racing.lateral_step(z,x(4),cmd(1),q,model);
    if x(4)<q.minV
        next = lab.racing.bicycle(x,cmd,p);
        return
    end
    r = motion(2);
    rearVy = motion(1)-q.lr*r;
    turn = p.dt*r;
    mid = x(3)+turn/2;
    vx = max(0,x(4)+p.dt*cmd(2));
    % Integrate the rear axle using the mean forward speed over this step.
    body = p.dt*[(x(4)+vx)/2, rearVy];
    if abs(turn)>1e-8, body = body*(sin(turn/2)/(turn/2)); end
    xy = x(1:2) + body*[cos(mid) sin(mid); -sin(mid) cos(mid)];
    next = [xy x(3)+turn vx];
end
