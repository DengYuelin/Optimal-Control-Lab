function q = rotation(phi)
    % ROTATION   SO(3) exponential in quaternion form.
    angle = vecnorm(phi);
    scale = sin(angle/2)./max(angle,eps);
    scale(angle<1e-8) = 0.5;
    q = [cos(angle/2);phi.*scale];
end
