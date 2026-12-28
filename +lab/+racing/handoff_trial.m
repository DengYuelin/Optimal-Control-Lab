function h = handoff_trial(previous,current,corrected,speed,wheel,target)
    % HANDOFF_TRIAL   Freeze a short reference; compare three feedback frames.
    % No map or future observation enters this 0.60 s kinematic counterfactual.
    arguments
        previous (1,3) double {mustBeFinite,mustBeReal}
        current (1,3) double {mustBeFinite,mustBeReal}
        corrected (1,3) double {mustBeFinite,mustBeReal}
        speed (1,1) double {mustBeFinite,mustBeReal,mustBePositive}
        wheel (1,1) double {mustBeFinite,mustBeReal}
        target (1,1) double {mustBeFinite,mustBeReal}
    end
    p = lab.racing.sim1_parameters();
    h.t = (0:60)'*p.dt;
    stride = round(p.Ts/p.dt);
    h.tick = (1:stride:numel(h.t)-1)';
    h.v = speed;
    h.target = target;
    % Extend the previous steering target as a local circular reference.
    % Skip one control period to get its reference NOW at the handoff.
    ref = zeros(numel(h.t)+stride,4);
    ref(1,:) = [previous speed];
    for j = 2:size(ref,1)
        ref(j,:) = lab.racing.bicycle(ref(j-1,:),[target 0],p);
    end
    h.reference = ref(stride+1:end,1:3);
    h.mapReference = lab.racing.frame_change(h.reference,current,corrected);
    [A,B] = lab.racing.path_linearization(p,speed,tan(target)/p.L);
    h.K = lab.control.discrete_lqr(A,B,diag(1./[.05 .15 .25].^2),1/.30^2);
    schedule = [(0:1)' repmat([target target h.K],2,1)];
    % X stays in the original continuous frame in all three branches.
    h.X = zeros(numel(h.t),4,3);
    h.wheel = zeros(numel(h.t),3);
    h.cmd = zeros(numel(h.tick),3);
    h.ey = zeros(numel(h.t),3);
    h.feedback = zeros(numel(h.tick),3,3);
    for m = 1:3
        h.X(1,:,m) = [current speed];
        h.wheel(1,m) = wheel;
        localRef = h.reference;
        if m==3, localRef = h.mapReference; end
        for j = 1:numel(h.t)
            x = h.X(j,:,m);
            err = deviation(x(1:3),h.reference(j,:));
            h.ey(j,m) = err(1);
            if j==numel(h.t), break; end
            if mod(j-1,stride)==0
                k = 1+(j-1)/stride;
                obs = x(1:3);
                if m~=1, obs = lab.racing.frame_change(obs,current,corrected); end
                err = deviation(obs,localRef(j,:));
                h.feedback(k,:,m) = [err h.wheel(j,m)-target];
                h.cmd(k,m) = lab.racing.track_step(schedule,0,err(1),err(2),h.wheel(j,m),p);
            end
            h.X(j+1,:,m) = lab.racing.bicycle(x,[h.wheel(j,m) 0],p);
            h.wheel(j+1,m) = lab.racing.steer_step(h.wheel(j,m),h.cmd(k,m),p,"servo");
        end
    end
    h.summary = table(["continuous";"poseOnly";"synchronized"],...
        100*reshape(h.feedback(1,1,:),[],1),rad2deg(reshape(h.feedback(1,2,:),[],1)),...
        h.cmd(1,:)',abs(h.cmd(1,:)'-target),100*max(abs(h.ey),[],1)',...
        'VariableNames',{'mode','inputCm','inputDeg','firstRad','jumpRad','peakCm'});
end

function e = deviation(x,q)
    a = x(3)-q(3);
    e = [(x(1:2)-q(1:2))*[-sin(q(3));cos(q(3))] atan2(sin(a),cos(a))];
end
