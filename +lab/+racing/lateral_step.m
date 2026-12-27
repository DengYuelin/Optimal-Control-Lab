function [next,motion,alpha,force] = lateral_step(z,vx,delta,q,model)
    % LATERAL_STEP   Initial body-frame state z = [lateral speed, yaw rate].
    % motion acts over this interval. The returned next state acts next interval.
    if vx<q.minV || model=="kinematic"
        yawRate = vx*tan(delta)/(q.lf+q.lr);
        motion = [q.lr*yawRate yawRate];
        next = motion;
        alpha = [NaN NaN];  % pure rolling does not predict axle forces
        force = [NaN NaN];
        return
    end
    vy = z(1);
    r = z(2);
    motion = z;
    % Slip is positive when the wheel points left of its velocity vector.
    alpha = [delta-atan2(vy+q.lf*r,vx), -atan2(vy-q.lr*r,vx)];
    force = q.C.*alpha;
    if model=="bounded"
        force = q.limit.*tanh(force./q.limit);
    elseif model~="linear"
        error('lab:UnknownTireModel','Expected linear or bounded tyres.')
    end
    front = force(1)*cos(delta);  % wheel frame to body frame
    rear = force(2);
    dvy = (front+rear)/q.m - vx*r;
    dr = (q.lf*front-q.lr*rear)/q.Iz;
    next = z + q.dt*[dvy dr];
end
