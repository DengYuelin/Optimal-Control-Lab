function pred = predict_lateral(vx,delta,q,model)
    % PREDICT_LATERAL   Conditional replay. No measured yaw, vy or yaw rate input.
    validateattributes(vx,{'double'},{'column','finite','real','nonnegative'})
    validateattributes(delta,{'double'},{'size',size(vx),'finite','real'})
    assert(ismember(model,["kinematic","linear","bounded"]),'Unknown model')
    n = numel(vx);
    motion = zeros(n,2);
    alpha = nan(n,2);
    force = nan(n,2);
    z = [0 0];
    for k = 1:n
        [z,motion(k,:),alpha(k,:),force(k,:)] = ...
            lab.racing.lateral_step(z,vx(k),delta(k),q,model);
    end
    pred = struct('vy',motion(:,1),'yawRate',motion(:,2),'slip',alpha,'force',force);
end
