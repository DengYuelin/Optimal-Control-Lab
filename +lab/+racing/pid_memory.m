function states = pid_memory(a,p)
    % PID_MEMORY   Post-update integrals and previous error for lesson 2.2.
    % Replay the ideal bicycle sample stream with an independent reset.
    samples = a.samples;
    states = zeros(height(samples),3);
    memory = [];
    for i = 1:height(samples)
        [u,memory] = lab.racing.controller(samples.ey_m(i),samples.vx_mps(i),a.vRef,p,memory);
        assert(norm(u-[samples.delta_rad(i),samples.a_mps2(i)],inf)<1e-10,...
            'lab:ReplayState','MATLAB state replay disagrees at sample %d.',i)
        states(i,:) = [memory.integral,memory.previous];
    end
end
