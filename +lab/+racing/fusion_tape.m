function [packet,ref] = fusion_tape(folder)
    % FUSION_TAPE   Instrument the 3.4 drive with controlled calibration errors.
    % Only packet goes to the estimator. The optional second output is for scoring.
    if nargin<1, folder = ''; end
    [z,truth] = lab.racing.sensing_log(folder);
    p = lab.racing.sim1_parameters();
    % Local rear-axle frame at launch. No exact orientation updates en route.
    a = truth.psi(1);
    xy = [truth.xR-truth.xR(1),truth.yR-truth.yR(1)]*[cos(a) -sin(a);sin(a) cos(a)];
    ref.pose = [xy unwrap(truth.psi)-a];
    ref.cal = [.02 .01 .03]; % speed scale, gyro bias (rad/s), gyro scale
    ref.control = (1:round(p.Ts/p.dt):height(z)-1)';
    stream = RandStream('mt19937ar','Seed',305);
    [~,omega] = lab.racing.encoder_counts(z.t,z.omegaRear*(1+ref.cal(1)),1024);
    packet.t = z.t;
    % Row i stores data for interval i -> i+1. Counts available at its end.
    packet.speed = p.wheelRadius*omega(2:end);
    packet.gyro = (1+ref.cal(3))*z.gyroZ(1:end-1)+ref.cal(2) ...
        +.003*randn(stream,height(z)-1,1);
    % Synthetic 10 Hz rear pose fixes. Stamps and arrival times are row IDs.
    packet.sigma = [.02 .02 .01];
    stamp = (11:10:height(z))';
    pose = ref.pose(stamp,:) + randn(stream,numel(stamp),3).*packet.sigma;
    pose(:,3) = mod(pose(:,3)+pi,2*pi)-pi;
    packet.fix = table(stamp,stamp,pose,'VariableNames',{'stamp','arrival','pose'});
end
