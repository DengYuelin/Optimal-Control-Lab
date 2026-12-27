function next = steer_step(delta,deltaCmd,p,mode)
    % STEER_STEP   One p.dt servo step (10 ms in INI). The current wheel angle drives this step.
    % tick = reach the target on the next tick, rate = impose only the slew rate.
    % lag = proportional servo only, servo = both effects (INI sim1).
    wheelError = deltaCmd-delta;
    if mode=="lag" || mode=="servo"
        change = p.dt*21.21*wheelError;
    else
        change = wheelError;
    end
    if mode=="rate" || mode=="servo"
        change = max(-3.2*p.dt,min(3.2*p.dt,change));
    end
    next = min(p.steer(2),max(p.steer(1),delta+change));
end
