function [m,gp] = remember(a,c)
    % REMEMBER   Keep a trajectory only if it reached hover within the tube.
    if ~a.valid
        error('lab:FlightHistory','Only successful flights have a cost to go.')
    end
    % V(1) is the cost of the entire recorded flight. V(end) is zero.
    % Stage i uses U(:,i) and the next position in X(1:3,i+1).
    [p,t] = lab.flight.path(a.s(2:end));
    e = a.X(1:3,2:end)-p;
    lag = sum(e.*t,1)./vecnorm(t);
    contour2 = max(0,sum(e.^2,1)-lag.^2);
    w = c.weight;
    stage = c.dt*(1+w(1)*contour2+w(2)*lag.^2+w(3)*sum(a.U.^2,1));
    m = struct('X',a.X,'s',a.s,'stage',stage,'V',[flip(cumsum(flip(stage))) 0]);

    % Learn only the missing acceleration as a function of world x.
    v = a.X(4:6,1:end-1);
    y = diff(a.X(4:6,:),1,2)/c.dt-a.U+c.drag*v.*abs(v);
    gp.x = a.X(1,1:end-1);
    gp.width = 0.85;                        % metres
    gp.noiseRatio = 0.03;
    K = exp(-0.5*((gp.x'-gp.x)/gp.width).^2);
    L = chol(K+gp.noiseRatio^2*eye(numel(gp.x)),'lower');
    gp.alpha = (L'\(L\y'))';
end
