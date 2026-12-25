function [xhat,Pi,Ke] = kalman_step(xhat,Pi,u,z,A,B,W,V,H)
    % KALMAN_STEP   Inputs are the posterior at k, the command at k and
    % measurement at k+1. Omit H for a full-state sensor.
    % W is a STATE covariance per step. V is a measurement covariance.
    % Only the command is known. The random force never enters the predictor.
    if nargin < 9, H = eye(size(Pi)); end
    assert(size(H,1)==numel(z) && size(H,2)==numel(xhat) && ...
        isequal(size(V),[numel(z) numel(z)]),'lab:Observation',...
        'The filter measurement model must match the sensor dimensions.');
    xp = A*xhat + B*u;
    Pp = A*Pi*A' + W;
    S = H*Pp*H' + V;
    assert(rcond(S)>eps,'lab:Innovation','Innovation covariance must be nonsingular.');
    Ke = (Pp*H') / S;
    xhat = xp + Ke*(z-H*xp);

    % Joseph form keeps both sources of posterior uncertainty visible.
    M = eye(size(Pi))-Ke*H;
    Pi = M*Pp*M' + Ke*V*Ke';
    Pi = (Pi+Pi')/2;
end
