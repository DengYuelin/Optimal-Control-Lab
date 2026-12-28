function p = sim1_parameters()
    % SIM1_PARAMETERS   Shared sim1 geometry and clocks, independent of map and pose.
    p.L = 0.256;
    p.lr = 0.12137;
    p.length = 0.41;
    p.width = 0.19;
    p.steer = [-0.466 0.434];
    p.accel = [-10 10];
    p.dt = 0.01;
    p.Ts = 0.04;
    p.wheelRadius = 0.030876; % m, sim1_car_parameters.yml
    p.imuX = 0.15;            % m ahead of the rear axle
    p.lidarX = 0.27;          % m added to the supplied INI pose (CG in this run)
end
