function [xhat,P,L] = kalman_step(xhat,P,u,y,A,B,W,V)
    % KALMAN_STEP   Full-state sensor. Inputs are the posterior at k, the
    % command at k and measurement at k+1. W is a STATE covariance per step.
    % Only the command is known. The random force never enters the predictor.
    xp = A*xhat + B*u;
    Pp = A*P*A' + W;
    S = Pp + V;
    assert(rcond(S)>eps,'lab:Innovation','Innovation covariance must be nonsingular.');
    L = Pp / S;
    xhat = xp + L*(y-xp);

    % Joseph form keeps both sources of posterior uncertainty visible.
    M = eye(size(P))-L;
    P = M*Pp*M' + L*V*L';
    P = (P+P')/2;
end
