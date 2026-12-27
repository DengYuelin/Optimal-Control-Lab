function [u,memory,match] = noisy_step(obs,p,vRef,schedule,memory)
    % NOISY_STEP   Only the black-box observation is available to feedback.
    % obs = [xCG yCG yaw vx actualWheel]. First call uses memory = [].
    if isempty(memory)
        memory = struct('last',p.first,'pi',[]);
    end
    rear = [obs(1:2)-p.lr*[cos(obs(3)) sin(obs(3))] obs(3:4)];
    [s,ey,~,memory.last] = lab.racing.project(rear,p,memory.last);
    epsi = lab.racing.heading_error(s,obs(3),p,memory.last);
    [u,memory.pi] = lab.racing.controller(ey,obs(4),vRef,p,memory.pi);
    u(1) = lab.racing.track_step(schedule,s,ey,epsi,obs(5),p);
    match = [s ey epsi];
end
