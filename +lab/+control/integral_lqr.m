function [K,P] = integral_lqr(A,B,Q,R,C,dt,Qi)
    % INTEGRAL_LQR   Accumulate selected tracking errors to reject a bias.
    % z(k+1) = z(k) + dt*C*(x(k)-xref(k)), with z(1) = 0.
    % K acts on [x-xref; z]. The command uses z BEFORE the current update.
    validateattributes(dt,{'double'},{'real','finite','scalar','positive'});
    validateattributes(C,{'double'},{'real','finite','2d','ncols',size(A,1)});
    nz = size(C,1);
    Aa = [A zeros(size(A,1),nz); dt*C eye(nz)];
    Ba = [B; zeros(nz,size(B,2))];
    [K,P] = lab.control.discrete_lqr(Aa,Ba,blkdiag(Q,Qi),R);
end
