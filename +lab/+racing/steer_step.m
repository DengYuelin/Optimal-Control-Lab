function next = steer_step(delta,target,p,mode)
%STEER_STEP  One 10 ms servo step. The current wheel angle drives this step.
% tick = reach the target next tick, rate = impose only the slew rate.
% lag = proportional servo only, servo = both effects (INI sim1).
    error = target-delta;
    if mode=="lag" || mode=="servo"
        change = p.dt*21.21*error;
    else
        change = error;
    end
    if mode=="rate" || mode=="servo"
        change = max(-3.2*p.dt,min(3.2*p.dt,change));
    end
    next = min(p.steer(2),max(p.steer(1),delta+change));
end
