function [K,P] = integral_lqr(A,B,Q,R,C,dt,Qi)
    % INTEGRAL_LQR   Accumulate selected tracking errors to reject a bias.
    % eta(k+1) = eta(k) + dt*C*(x(k)-xref(k)), with eta(1) = 0.
    % K acts on [x-xref; eta]. The command uses eta BEFORE the current update.
    validateattributes(dt,{'double'},{'real','finite','scalar','positive'});
    validateattributes(C,{'double'},{'real','finite','2d','ncols',size(A,1)});
    nIntegral = size(C,1);
    Aa = [A zeros(size(A,1),nIntegral); dt*C eye(nIntegral)];
    Ba = [B; zeros(nIntegral,size(B,2))];
    [K,P] = lab.control.discrete_lqr(Aa,Ba,blkdiag(Q,Qi),R);
end
