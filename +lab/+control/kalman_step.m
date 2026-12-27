function [xhat,Pi,Ke] = kalman_step(xhat,Pi,u,z,A,B,W,V,Hobs)
    % KALMAN_STEP   Inputs are the posterior at k, the command at k and
    % measurement at k+1. Omit Hobs for a full-state sensor.
    % W is a STATE covariance per step. V is a measurement covariance.
    % Only the command is known. The random force never enters the predictor.
    if nargin < 9, Hobs = eye(size(Pi)); end
    assert(size(Hobs,1)==numel(z) && size(Hobs,2)==numel(xhat) && ...
        isequal(size(V),[numel(z) numel(z)]),'lab:Observation',...
        'The filter measurement model must match the sensor dimensions.');
    xPred = A*xhat + B*u;
    PiPred = A*Pi*A' + W;
    S = Hobs*PiPred*Hobs' + V;
    assert(rcond(S)>eps,'lab:Innovation','Innovation covariance must be nonsingular.');
    Ke = (PiPred*Hobs') / S;
    xhat = xPred + Ke*(z-Hobs*xPred);

    % Joseph form keeps both sources of posterior uncertainty visible.
    M = eye(size(Pi))-Ke*Hobs;
    Pi = M*PiPred*M' + Ke*V*Ke';
    Pi = (Pi+Pi')/2;
end
