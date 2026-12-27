function r = cartpole_switch(speedLimit)
    % CARTPOLE_SWITCH   Does angular speed matter at the LQR handoff?
    % Only the gate changes between columns. Once engaged, LQR stays on.
    % The first row reproduces the original reference in column one.
    if nargin < 1, speedLimit = 0.4; end
    validateattributes(speedLimit,{'double'},{'real','positive','scalar','finite'})
    [obj,dt,T] = lab.cartpole.nominal_model();
    r.tseq = 0:dt:T;
    r.goal = [0;pi;0;0];
    r.angleLimit = 0.6;
    r.speedLimit = speedLimit;
    r.travelLimit = 2;          % Scoring line only. No simulated rail collision.
    r.tolerance = 0.01;         % Each state in its own SI units, last second.

    % Only the full swing needs the original symmetry-breaking first kick.
    % For the two near-upright starts, gate the first command immediately.
    starts = [zeros(4,1), [0;pi-0.2;0;0.2], [0;pi-0.2;0;1.3]];
    scenarios = ["Swing-up" "Slow" "Fast"];
    policies = ["Angle only" "Angle + speed"];
    limits = [Inf speedLimit];
    tail = r.tseq >= T-1;
    rows = cell(6,1);
    for i = 1:3
        for j = 1:2
            [X,U,isLQR] = lab.cartpole.generate_ref_traj(starts(:,i),obj,r.goal,dt,T,...
                angleLimit=r.angleLimit,speedLimit=limits(j),kick=(i==1));
            energy = 0.5*X(4,:).^2-cos(X(2,:));
            k = find(isLQR,1);
            switchTime = NaN;
            switchSpeed = NaN;
            if ~isempty(k)
                switchTime = r.tseq(k);
                switchSpeed = abs(X(4,k));
            end
            peakTravel = max(abs(X(1,:)));
            settled = all(abs(X(:,tail)-r.goal)<=r.tolerance,'all');
            success = settled && peakTravel<=r.travelLimit;
            r.runs(i,j) = struct('X',X,'U',U,'energy',energy,'isLQR',isLQR,...
                'switchTime',switchTime,'settled',settled,'success',success);
            rows{2*(i-1)+j} = struct('scenario',scenarios(i),'policy',policies(j),...
                'switchTime',switchTime,'switchSpeed',switchSpeed,...
                'peakForce',max(abs(U)),'peakTravel',peakTravel,...
                'endAngleError',abs(X(2,end)-pi),'endSpeed',abs(X(4,end)),...
                'settled',settled,'success',success);
        end
    end
    r.summary = struct2table(vertcat(rows{:}));
end
