function w = disturbance(x,scale)
    % DISTURBANCE   Local headwind and crosswind, in m/s^2, zero at hover.
    % x is the first world position coordinate. Simulation and scoring only.
    bump = max(0,sin(pi*min(1,max(0,x/6)))).^2;
    w = scale*[-1.4*bump; 0.9*bump.*cos(pi*x/3); zeros(size(x))];
end
