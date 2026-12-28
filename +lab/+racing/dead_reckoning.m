function [path,deltaHat,counts] = dead_reckoning(z,gyroBias,accelBias)
    % DEAD_RECKONING   Estimate rear-axle motion from packet history alone.
    % Start at rest at the local origin, straight wheels. Columns [xR yR psi].
    % Bias inputs in rad/s and m/s^2 affect only the labelled sensitivity runs.
    arguments
        z table
        gyroBias (1,1) double {mustBeFinite,mustBeReal} = .01
        accelBias (1,1) double {mustBeFinite,mustBeReal} = .02
    end
    p = lab.racing.sim1_parameters();
    h = p.dt;
    n = height(z);
    assert(n>=2 && all(isfinite(z{:,["t","omegaRear","gyroZ","ax","ay"]}),'all') && ...
        max(abs(diff(z.t)-h))<1e-8 && all(isfinite(z.deltaApplied(1:end-1))),...
        'lab:Odometry','Expected finite sim1 observations and a continuous 10 ms clock.')
    % A count increment is available at the END of its 10 ms interval.
    [counts,omega] = lab.racing.encoder_counts(z.t,z.omegaRear,1024);
    vx = p.wheelRadius*omega(2:end);
    deltaHat = zeros(n,1);
    path.bicycle = zeros(n,3);
    for j = 1:n-1
        % The steering command updates the next wheel angle, never this one.
        state = [path.bicycle(j,:) vx(j)];
        next = lab.racing.bicycle(state,[deltaHat(j) 0],p);
        path.bicycle(j+1,:) = next(1:3);
        deltaHat(j+1) = lab.racing.steer_step(deltaHat(j),z.deltaApplied(j),p,"servo");
    end
    % Change only the source of the turn increment. Both assume zero
    % lateral speed at the rear axle, even in the final right turn.
    wheel = [vx zeros(n-1,1)];
    path.gyro = integrate(wheel,z.gyroZ,h);
    path.gyroBias = integrate(wheel,z.gyroZ+gyroBias,h);

    % No wheel speed or steering enters either inertial trajectory.
    path.imu = inertial(z.ax,z.ay,z.gyroZ,h,p.imuX);
    path.imuBias = inertial(z.ax+accelBias,z.ay,z.gyroZ,h,p.imuX);
end

function x = integrate(velocity,rate,h)
    % Integrate each constant body twist on its arc, as in racing.bicycle.
    half = h*rate(1:end-1)/2;
    psi = [0;cumsum(2*half)];
    scale = ones(size(half));
    turn = abs(half)>1e-8;
    scale(turn) = sin(half(turn))./half(turn);
    mid = psi(1:end-1)+half;
    c = cos(mid);
    s = sin(mid);
    dx = h*scale.*(c.*velocity(:,1)-s.*velocity(:,2));
    dy = h*scale.*(s.*velocity(:,1)+c.*velocity(:,2));
    x = [[0 0];cumsum([dx dy],1)];
    x(:,3) = psi;
end

function x = inertial(ax,ay,rate,h,arm)
    % In the body frame the accelerometer measures dv/dt + r J v at
    % its own mount. INI reports that difference at the interval end.
    v = zeros(numel(rate),2);
    for j = 2:numel(rate)
        q = h*rate(j);
        v(j,:) = ([1 -q;q 1] \ (v(j-1,:)' + h*[ax(j);ay(j)]))';
    end
    x = integrate(v(1:end-1,:),rate,h);
    % Shift the IMU's relative displacement back to the rear axle.
    x(:,1:2) = x(:,1:2)+arm*[1-cos(x(:,3)) -sin(x(:,3))];
end
