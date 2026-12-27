function [A,B] = path_linearization(p,v,kappa)
%PATH_LINEARIZATION  Local Frenet error model with the 2.2 steering servo.
% State [ey; epsi; delta-deltaRef], input u-uFF. Forward motion only.
    validateattributes(v,{'double'},{'scalar','real','positive','finite'})
    validateattributes(kappa,{'double'},{'scalar','real','finite'})
    n = round(p.Ts/p.dt);
    assert(n>=1 && abs(n*p.dt-p.Ts)<1e-10,'Expected integer steps per control tick.')
    % Over one physics interval the current wheel angle drives the bicycle.
    F = [0 v 0; -v*kappa^2 0 v*(1+(p.L*kappa)^2)/p.L; 0 0 0];
    E = expm(p.dt*F);
    % Only then does the unsaturated servo reach its next angle.
    alpha = 21.21*p.dt;
    M = [E zeros(3,1); 0 0 0 1];
    M(3,:) = [0 0 1-alpha alpha];
    held = M^n;
    A = held(1:3,1:3);
    B = held(1:3,4);
end
