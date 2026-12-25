function [K,P] = continuous_lqr(m,Q,R)
    % CONTINUOUS_LQR   Closed-form CARE for the double integrator only.
    % For A = [0 1;0 0], B = [0;1/m], diagonal Q and scalar R,
    % write P = [a b;b c] and equate each element of the Riccati equation.
    validateattributes(m,{'double'},{'scalar','real','finite','positive'});
    validateattributes(Q,{'double'},{'size',[2 2],'real','finite'});
    validateattributes(R,{'double'},{'scalar','real','finite','positive'});
    assert(isdiag(Q) && Q(1,1)>0 && Q(2,2)>=0,...
        'Use diagonal Q with positive position and nonnegative velocity weight.');

    b = m*sqrt(R*Q(1,1));             % Q(1,1) = b^2/(m^2*R)
    c = m*sqrt(R*(Q(2,2)+2*b));       % Q(2,2) + 2*b = c^2/(m^2*R)
    a = b*c/(m^2*R);
    P = [a b; b c];
    K = [b c]/(m*R);                  % apply u = -K*(x-xgoal)
end
