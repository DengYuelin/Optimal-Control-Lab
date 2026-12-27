function c = mission()
    % MISSION   Outer loop, SI units, z up. Each run begins at rest.
    c.dt = 0.1;
    c.H = 10;
    c.radius = 0.35;
    c.maxInput = 4.5;             % norm of command before drag and wind (m/s^2)
    c.drag = 0.25;
    c.start = [lab.flight.path(0);zeros(3,1)];
    c.goal = [lab.flight.path(1);zeros(3,1)];
    c.clock = 5.0;
    c.maxSteps = 130;
    c.wind = 1;                   % only the simulator reads this parameter
    c.gp = [];
    c.history = [];
    c.mode = "progress";
    c.advance = 6;                % reward per unit of dimensionless progress
    c.weight = [8 18 0.018];      % contour, lag, acceleration
end
