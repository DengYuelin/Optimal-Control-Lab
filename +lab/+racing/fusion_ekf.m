function out = fusion_ekf(packet,mode,gate,estimate)
    % FUSION_EKF   Causal rear-axle EKF for a stream of time-stamped pose fixes.
    % State [xR yR psi speedScale gyroBias gyroScale]. Gyro bias in rad/s.
    % mode="arrival" treats each delivered fix as current. "aligned" revisits
    % the measurement time and replays every subsequent prediction and update.
    arguments
        packet (1,1) struct
        mode (1,1) string {mustBeMember(mode,["aligned","arrival"])} = "aligned"
        gate (1,1) double {mustBeReal,mustBePositive} = Inf
        estimate (1,1) logical = true
    end
    n = numel(packet.t);
    fix = packet.fix;
    m = height(fix);
    h = .01;
    assert(n>=2 && isequal(size(packet.t),[n 1]) && all(isfinite(packet.t)) && ...
        max(abs(diff(packet.t)-h))<1e-8 && isequal(size(packet.speed),[n-1 1]) && ...
        isequal(size(packet.gyro),[n-1 1]) && all(isfinite([packet.speed;packet.gyro])),...
        'lab:FusionClock','Expected speed and rate on every 10 ms interval.')
    assert(isequal(size(packet.sigma),[1 3]) && all(isfinite(packet.sigma) & packet.sigma>0) && ...
        isequal(size(fix.pose),[m 3]) && all(isfinite([fix.pose fix.stamp fix.arrival]),'all') && ...
        all(fix.stamp>=2 & fix.stamp<=n & fix.stamp==round(fix.stamp) & ...
        fix.arrival>=fix.stamp & fix.arrival==round(fix.arrival)),...
        'lab:FixTime','Expected finite pose fixes arriving on or after the measurement step.')
    V = diag(packet.sigma.^2);
    % The launch frame is known. Calibration errors are unknown constants.
    buffer = zeros(n,6);
    cov = zeros(6,6,n);
    cov(:,:,1) = diag([0 0 0 .05 .03 .05].^2)*estimate;
    out.x = buffer;
    out.sigma = zeros(n,6);
    out.sigma(1,:) = sqrt(diag(cov(:,:,1)))';
    out.extraSteps = zeros(n,1);
    % Diagnostics per packet; pending measurements have no decision yet.
    out.innovation = nan(m,3);
    out.nis = nan(m,1);
    out.accepted = false(m,1);
    out.received = fix.arrival<=n;
    arrivals = cell(n,1);
    for id = find(out.received)'
        arrivals{fix.arrival(id)}(end+1) = id;
    end
    known = cell(n,1);
    for j = 2:n
        first = j;
        for id = arrivals{j}
            when = j;
            if mode=="aligned", when = fix.stamp(id); end
            known{when}(end+1) = id;
            first = min(first,when);
        end
        % Only the internal history changes. Never revise an output that
        % a controller would already have consumed on an earlier cycle.
        out.extraSteps(j) = j-first;
        for k = first:j
            [x,Pi] = predict(buffer(k-1,:)',cov(:,:,k-1),packet.speed(k-1),packet.gyro(k-1),h);
            for id = known{k}
                innovation = fix.pose(id,:)'-x(1:3);
                innovation(3) = mod(innovation(3)+pi,2*pi)-pi;
                S = Pi(1:3,1:3)+V;
                out.innovation(id,:) = innovation';
                out.nis(id) = innovation'*(S\innovation);
                out.accepted(id) = out.nis(id)<=gate;
                if out.accepted(id)
                    Ke = Pi(:,1:3)/S;
                    x = x+Ke*innovation;
                    D = eye(6)-[Ke zeros(6,3)];
                    Pi = D*Pi*D'+Ke*V*Ke';
                end
            end
            buffer(k,:) = x';
            cov(:,:,k) = (Pi+Pi')/2;
        end
        out.x(j,:) = buffer(j,:);
        out.sigma(j,:) = sqrt(diag(cov(:,:,j)))';
    end
    out.finalCov = cov(:,:,n);
end

function [x,Pi] = predict(x,Pi,speed,gyro,h)
    % Midpoint approximation of the 3.4 circular arc, with scale factors.
    assert(all(1+x([4 6])>0),'lab:Scale','Nonpositive sensor gain.')
    d = h*speed/(1+x(4));
    turn = h*(gyro-x(5))/(1+x(6));
    yaw = x(3)+turn/2;
    f = [cos(yaw);sin(yaw)];
    left = [-sin(yaw);cos(yaw)];
    A = eye(6);
    A(1:2,3) = d*left;
    A(1:2,4) = -d*f/(1+x(4));
    A(3,5:6) = -[h turn]/(1+x(6));
    A(1:2,5:6) = (d/2)*left*A(3,5:6);
    x(1:3) = x(1:3)+[d*f;turn];
    % Unmodeled lateral motion is much larger than longitudinal error.
    W = zeros(6);
    W(1:2,1:2) = [f left]*diag([.002 .012].^2)*[f left]';
    W(3,3) = .0005^2;
    Pi = A*Pi*A'+W;
end
