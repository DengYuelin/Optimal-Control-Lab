function [cmd,memory] = controller(ey,vx,vRef,p,memory)
    % CONTROLLER   One control sample. Pass [] at reset. Outputs [rad, m/s^2].
    e = [-ey, vRef-vx];
    if isempty(memory)
        memory = struct('integral',[0 0],'previous',e(1));
    end
    rate = (e(1)-memory.previous)/p.Ts;
    memory.previous = e(1);
    proportional = [p.pid(1) p.pi(1)].*e;
    Ki = [p.pid(2) p.pi(2)];
    base = proportional + [p.pid(3)*rate 0];
    trial = memory.integral + p.Ts*e;
    free = base + Ki.*trial;
    lo = [p.steer(1) p.accel(1)];
    hi = [p.steer(2) p.accel(2)];
    % Conditional integration. Allow the integrator to unwind at either stop.
    holdI = (free>hi & e>0) | (free<lo & e<0);
    trial(holdI) = memory.integral(holdI);
    memory.integral = trial;
    cmd = min(hi,max(lo,base + Ki.*trial));
end
