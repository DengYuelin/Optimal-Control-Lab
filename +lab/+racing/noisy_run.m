function a = noisy_run(p,d,mode,seed)
    % NOISY_RUN   MATLAB kinematic reference with the same 10 ms servo as 2.5.
    schedule = d.base;
    if isfield(d.schedules,mode), schedule = d.schedules.(mode); end
    stride = round(p.Ts/p.dt);
    n = ceil(40/p.Ts);
    tape = lab.racing.noise_tape(d,mode,seed,n);
    sample = zeros(n,11);
    truth = zeros(n,5);
    scoringSegment = p.first;
    memory = [];
    x = p.x0;
    wheel = 0;
    count = 0;
    status = "timeout";
    for physicsTick = 0:n*stride
        [s,~,~,scoringSegment] = lab.racing.project(x,p,scoringSegment);
        if lab.racing.hitWall(x,p)
            status = "contact";
            break
        elseif s>=p.grid(end)
            status = "finished";
            break
        elseif physicsTick==n*stride
            break
        end
        if mod(physicsTick,stride)==0
            count = count+1;
            e = tape(count,:);
            tangent = [cos(x(3)) sin(x(3))];
            raw = [x(1:2)+p.lr*tangent x(3:4) wheel];
            obs = raw+e(1:5);
            obs(1:2) = obs(1:2)+e(6)*[-tangent(2) tangent(1)];
            [u,memory,match] = lab.racing.noisy_step(obs,p,d.v,schedule,memory);
            sample(count,:) = [physicsTick*p.dt obs match u];
            truth(count,:) = raw;
            applied = min(p.steer(2),max(p.steer(1),u(1)+e(7)));
        end
        x = lab.racing.bicycle(x,[wheel u(2)],p);
        wheel = lab.racing.steer_step(wheel,applied,p,"servo");
    end
    a.status = status;
    a.sample = sample(1:count,:);
    a.truth = truth(1:count,:);
    a.endState = [x(1:2)+p.lr*[cos(x(3)) sin(x(3))] x(3:4) wheel];
    a.seconds = physicsTick*p.dt;
end
