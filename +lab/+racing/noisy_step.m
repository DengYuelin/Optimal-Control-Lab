function [u,memory,match] = noisy_step(obs,p,v,schedule,memory)
%NOISY_STEP  Only the black-box observation is available to feedback.
% obs = [xCG yCG yaw vx actualWheel]. First call uses memory = [].
    if isempty(memory)
        memory = struct('last',p.first,'pi',[]);
    end
    rear = [obs(1:2)-p.lr*[cos(obs(3)) sin(obs(3))] obs(3:4)];
    [s,e,~,memory.last] = lab.racing.project(rear,p,memory.last);
    h = lab.racing.heading_error(s,obs(3),p,memory.last);
    [u,memory.pi] = lab.racing.controller(e,obs(4),v,p,memory.pi);
    u(1) = lab.racing.track_step(schedule,s,e,h,obs(5),p);
    match = [s e h];
end
